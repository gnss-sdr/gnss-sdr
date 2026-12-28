/*!
 * \file zcu208_signal_source_fpga.cc
 * \brief Signal source for the AMD ZCU208 evaluation board
 * directly connected to the FPGA accelerators.
 * This source implements only the ZCU208 control. It is NOT compatible with
 * conventional SDR acquisition and tracking blocks.
 * \authors <ul>
 *          <li> Marc Majoral, mmajoral(at)cttc.es
 *          </ul>
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2026  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#include "zcu208_signal_source_fpga.h"
#include "configuration_interface.h"
#include "gnss_sdr_flags.h"
#include <algorithm>  // for std::min
#include <cerrno>     // errno, EINTR
#include <chrono>     // for std::chrono
#include <cstdio>     // std::snprintf
#include <cstring>    // std::strerror
#include <exception>  // for std::exception
#include <fcntl.h>    // open, O_RDWR, O_CLOEXEC
#include <iostream>   // for std::cout
#include <iterator>   // for std::size
#include <linux/gpio.h>
#include <linux/i2c-dev.h>  // I2C_FUNCS, I2C_RDWR, i2c_rdwr_ioctl_data
#include <linux/i2c.h>      // i2c_msg, I2C_FUNC_I2C
#include <numeric>          // for std::gcd
#include <sstream>
#include <stdexcept>    // for std::runtime_error
#include <sys/file.h>   // For flock(), LOCK_EX, LOCK_NB, and LOCK_UN
#include <sys/ioctl.h>  // ioctl
#include <system_error>
#include <unistd.h>  // access, close

#if USE_GLOG_AND_GFLAGS
#include <glog/logging.h>
#else
#include <absl/log/check.h>
#include <absl/log/log.h>
#endif

ZCU208SignalSourceFPGA::ZCU208SignalSourceFPGA(const ConfigurationInterface* configuration,
    const std::string& role, unsigned int in_stream, unsigned int out_stream,
    Concurrent_Queue<pmt::pmt_t>* queue __attribute__((unused)))
    : SignalSourceBase(configuration, role, std::string("ZCU208_Signal_Source_FPGA")),
      bus(configuration->property(role + ".i2c", std::string{})),
      in_stream_(in_stream),
      out_stream_(out_stream),
      item_size_(sizeof(int8_t)),
      rx1_enable_(configuration->property(role + ".rx1_enable", true)),
      rx2_enable_(configuration->property(role + ".rx2_enable", true)),
      enable_dynamic_bit_selection_(configuration->property(role + ".enable_dynamic_bit_selection", true)),
      enable_ovf_check_buffer_monitor_active_(true),
      dump_(configuration->property(role + ".dump", false)),
#if USE_GLOG_AND_GFLAGS
      rf_shutdown_(configuration->property(role + ".rf_shutdown", FLAGS_rf_shutdown))
#else
      rf_shutdown_(configuration->property(role + ".rf_shutdown", absl::GetFlag(FLAGS_rf_shutdown)))
#endif
{
    // basic checks

    CHECK(rx1_enable_ || rx2_enable_) << "At least one RX channel must be enabled.";

    const uint32_t num_freq_bands = (rx1_enable_ && rx2_enable_) ? 2 : 1;

    if (in_stream_ > 0)
        {
            LOG(ERROR) << "A signal source does not have an input stream";
        }
    if (out_stream_ > 1)
        {
            LOG(ERROR) << "This implementation only supports one output stream";
        }

    // Resolve the CLK104 mux channel's sysfs link to its /dev/i2c-N device path.
    if (bus.empty())
        {
            bus = find_clk104_i2c();
        }
    std::cout << "using device " << bus << std::endl;

    // configure CLK104 board

    uint64_t sampling_frequency_hz = configuration->property(role + ".sampling_frequency_hz", DEFAULT_SAMPLING_FREQUENCY_HZ);
    uint32_t reference_clock_frequency_hz = configuration->property(role + ".reference_clock_frequency_hz", DEFAULT_REFERENCE_CLOCK_FREQUENCY_HZ);
    uint32_t reference_clock_input = configuration->property(role + ".reference_clock_input", DEFAULT_REFERENCE_CLOCK_INPUT);

    try
        {
            // Frequencies are in Hz; RFDC configuration is performed separately.
            auto plan = compute_clock_plan(reference_clock_frequency_hz, sampling_frequency_hz, reference_clock_input);
            print_plan(plan);
            open_clk104_bridge(bus);
            open_clk104_mux(configuration->property(role + ".clk104_gpio_device", std::string("a0090000.gpio")));
            setup_clk104_bridge();
            std::cout << "Programming LMK (SS1)...\n";
            for (auto w : plan.lmk_registers)
                {
                    write_register(0x02, w);
                }
            select_lmk_readback();
            verify_registers(plan.lmk_registers, true);
            wait_for_lmk_lock();
            select_mux_input(0);  // ADC MUXOUT
            // Keep MUXOUT on SPI until verification finishes. Restore lock
            // indication without triggering another VCO calibration.
            const auto final_r0 = plan.lmx_registers.back() & ~LMX_FCAL_EN_MASK;
            for (auto& word : plan.lmx_registers)
                {
                    if ((word >> 16) == 0)
                        {
                            word &= ~LMX_MUXOUT_LD_SEL_MASK;
                        }
                }
            std::cout << "Programming ADC LMX (SS3)...\n";
            try
                {
                    for (unsigned i = 0; i < plan.lmx_registers.size(); ++i)
                        {
                            write_register(0x08, plan.lmx_registers[i]);
                            // Extra time after reset and between the two final FCAL writes.
                            if (i == 0 || i == 1 || plan.lmx_registers[i] >> 16 == 0)
                                {
                                    delay(10);
                                }
                        }
                    verify_registers(plan.lmx_registers, false);
                    wait_for_lmx_lock();
                }
            catch (...)
                {
                    try
                        {
                            write_register(0x08, final_r0);
                        }
                    catch (const std::exception& e)
                        {
                            LOG(WARNING) << "Cannot restore ADC MUXOUT: " << e.what();
                        }
                    throw;
                }
            write_register(0x08, final_r0);
            std::cout << "CLK104 register verification passed. LMK PLL1, LMK PLL2 and ADC LMX report lock.\n"
                         "Output frequency has not been measured.\n";
        }
    catch (const std::exception& e)
        {
            close_clk104_devices();
            LOG(ERROR) << "Problem configuring CLK104: " << e.what();
            throw;
        }

    // Close the CLK104 devices even if the try block throws a type that
    // the first catch cannot handle. Exceptions rethrown there skip this catch.
    catch (...)
        {
            close_clk104_devices();
            throw;
        }
    close_clk104_devices();

    // configure FPGA switch, buffer monitor and dynamic bits selector

    switch_fpga = std::make_shared<Fpga_Switch>();
    switch_fpga->set_switch_position(REAL_TIME_MODE);

    std::string dump_filename = configuration->property(role + ".dump_filename", DEFAULT_DUMP_FILENAME);

    buffer_monitor_fpga = std::make_shared<Fpga_buffer_monitor>(num_freq_bands, dump_, dump_filename);
    thread_buffer_monitor = std::thread([&] { run_buffer_monitor_process(); });

    // dynamic bits selection

    if (enable_dynamic_bit_selection_)
        {
            dynamic_bit_selection_fpga = std::make_shared<Fpga_dynamic_bit_selection>(rx1_enable_, rx2_enable_);
            thread_dynamic_bit_selection = std::thread([&] { run_dynamic_bit_selection_process(); });
        }
}


ZCU208SignalSourceFPGA::~ZCU208SignalSourceFPGA()
{
    // disable buffer overflow checking and buffer monitoring
    {
        std::lock_guard<std::mutex> lock_buffer_monitor(buffer_monitor_mutex);
        enable_ovf_check_buffer_monitor_active_ = false;
    }

    if (thread_buffer_monitor.joinable())
        {
            thread_buffer_monitor.join();
        }
    bool bit_selection_enabled = false;
    {
        std::lock_guard<std::mutex> lock_dyn_bit_sel(dynamic_bit_selection_mutex);
        bit_selection_enabled = enable_dynamic_bit_selection_;
    }

    if (bit_selection_enabled == true)
        {
            {
                std::lock_guard<std::mutex> lock(dynamic_bit_selection_mutex);
                enable_dynamic_bit_selection_ = false;
            }

            if (thread_dynamic_bit_selection.joinable())
                {
                    thread_dynamic_bit_selection.join();
                }
        }

    // Power down CLK104 clock generation after stopping the FPGA buffer monitor and bit-selection threads.
    if (rf_shutdown_)
        {
            try
                {
                    open_clk104_bridge(bus);
                    setup_clk104_bridge();
                    const auto power_down = [this](unsigned char select, uint32_t word, const char* device) {
                        try
                            {
                                write_register(select, word);
                            }
                        catch (const std::exception& e)
                            {
                                LOG(WARNING) << "Problem shutting down CLK104 " << device << ": " << e.what();
                            }
                    };
                    // LMX2594 R0: set POWERDOWN and clear FCAL_EN, preserving the other bits.
                    const auto lmx_r0 = lmx_profile[std::size(lmx_profile) - 1].value;
                    power_down(0x08, (lmx_r0 & ~uint32_t{0x08}) | uint32_t{0x01}, "ADC LMX");
                    // LMK register 0x0002: POWERDOWN=1. Disable the reference last.
                    power_down(0x02, 0x000201U, "LMK");
                }
            catch (const std::exception& e)
                {
                    LOG(WARNING) << "Problem accessing CLK104 for shutdown: " << e.what();
                }
            close_clk104_devices();
        }
}


void ZCU208SignalSourceFPGA::connect(gr::top_block_sptr top_block)
{
    if (top_block)
        { /* top_block is not null */
        };
    DLOG(INFO) << "ZCU208 FPGA source nothing to connect";
}


void ZCU208SignalSourceFPGA::disconnect(gr::top_block_sptr top_block)
{
    if (top_block)
        { /* top_block is not null */
        };
    DLOG(INFO) << "ZCU208 FPGA source nothing to disconnect";
}


gr::basic_block_sptr ZCU208SignalSourceFPGA::get_left_block()
{
    LOG(WARNING) << "Trying to get signal source left block.";
    return {};
}


gr::basic_block_sptr ZCU208SignalSourceFPGA::get_right_block()
{
    return {};
}


std::string ZCU208SignalSourceFPGA::find_clk104_i2c()
{
    // Resolve the CLK104 mux channel's sysfs link to its /dev/i2c-N device path.
    errorlib::error_code ec;
    const auto adapter = fs::canonical(LINK, ec);

    if (ec)
        {
            throw std::runtime_error("Cannot resolve CLK104 I2C link: " + LINK.string() + ": " + ec.message());
        }

    const auto device = fs::path("/dev") / adapter.filename();

    const bool exists = fs::exists(device, ec);

    if (ec)
        {
            throw std::runtime_error("Cannot check CLK104 I2C device: " + device.string() + ": " + ec.message());
        }

    if (!exists)
        {
            throw std::runtime_error("CLK104 I2C device not found: " + device.string());
        }

    return device.string();
}


void ZCU208SignalSourceFPGA::open_clk104_bridge(const std::string& path)
{
    // Require a Linux child adapter of the board's I2C mux, already routed
    // by the kernel. Never manually race the kernel for the mux register.
    auto slash = path.find_last_of('/');
    auto node = path.substr(slash == std::string::npos ? 0 : slash + 1);
    if (node.rfind("i2c-", 0) != 0 || node.size() == 4 ||
        node.substr(4).find_first_not_of("0123456789") != std::string::npos)
        {
            throw std::runtime_error("Use an explicit /dev/i2c-N adapter path");
        }
    const auto sysdev = "/sys/bus/i2c/devices/" + node.substr(4) + "-002f/driver";
    if (access(sysdev.c_str(), F_OK) == 0)
        {
            throw std::runtime_error("Bridge 0x2f has a bound kernel driver; use its SPI interface instead.");
        }
    clk104_i2c_fd_ = open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (clk104_i2c_fd_ < 0)
        {
            throw std::runtime_error("Cannot open " + path + ": " + std::strerror(errno));
        }
    if (flock(clk104_i2c_fd_, LOCK_EX | LOCK_NB) < 0)
        {
            const std::string error = std::strerror(errno);
            throw std::runtime_error("Failed to lock I2C adapter: " + error);
        }
    unsigned long funcs = 0;  // NOLINT(google-runtime-int)
    if (ioctl(clk104_i2c_fd_, I2C_FUNCS, &funcs) < 0 || !(funcs & I2C_FUNC_I2C))
        {
            throw std::runtime_error("Adapter does not support I2C_RDWR transfers");
        }
}


// ZCU208 Bank 68: AXI GPIO bits 0/1 drive CLK104 U12 S0/S1 via C11/B12.
// Resolve the platform device at runtime because gpiochip numbers vary.
void ZCU208SignalSourceFPGA::open_clk104_mux(const std::string& controller)
{
    const auto path = fs::path("/sys/bus/platform/devices") / controller;
    if (!fs::is_directory(path))
        {
            throw std::runtime_error("Missing CLK104 AXI GPIO " + path.string() + ". Check the running device tree and clk104_gpio_device.");
        }
    for (const auto& entry : fs::directory_iterator(path))
        {
            const auto name = entry.path().filename().string();
            if (name.rfind("gpiochip", 0) != 0)
                {
                    continue;
                }
            const int chip = open(("/dev/" + name).c_str(), O_RDONLY | O_CLOEXEC);
            if (chip < 0)
                {
                    throw std::system_error(errno, std::generic_category(), "Opening " + name);
                }
            gpiochip_info info{};
            if (ioctl(chip, GPIO_GET_CHIPINFO_IOCTL, &info) < 0)
                {
                    const int error = errno;
                    close(chip);
                    throw std::system_error(error, std::generic_category(), "Inspecting " + name);
                }
            if (info.lines != 2)
                {
                    close(chip);
                    throw std::runtime_error("Expected two GPIO lines on CLK104 AXI GPIO " + controller);
                }
            gpio_v2_line_request request{};
            request.offsets[0] = 0;
            request.offsets[1] = 1;
            request.num_lines = 2;
            std::snprintf(request.consumer, sizeof(request.consumer), "%s", "gnss-sdr-clk104");
            request.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
            request.config.num_attrs = 1;
            request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
            request.config.attrs[0].attr.values = 2;  // U12 I2A, LMK STATUS_LD1
            request.config.attrs[0].mask = 3;
            const int result = ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &request);
            const int error = errno;
            close(chip);
            if (result < 0)
                {
                    throw std::system_error(error, std::generic_category(), "Selecting CLK104 LMK readback");
                }
            clk104_mux_fd_ = request.fd;
            std::cout << "CLK104 AXI GPIO " << controller << " on /dev/" << name << " (SEL0=0, SEL1=1)\n";
            return;
        }
    throw std::runtime_error("No gpiochip under " + path.string() + ". Check the Xilinx GPIO driver.");
}


void ZCU208SignalSourceFPGA::close_clk104_devices() noexcept
{
    if (clk104_mux_fd_ >= 0)
        {
            close(clk104_mux_fd_);
            clk104_mux_fd_ = -1;
        }
    if (clk104_i2c_fd_ >= 0)
        {
            close(clk104_i2c_fd_);
            clk104_i2c_fd_ = -1;
        }
}


void ZCU208SignalSourceFPGA::setup_clk104_bridge()
{
    unsigned char b[] = {0xf0, 0x03};
    transfer_clk104(b, 2);
}


void ZCU208SignalSourceFPGA::transfer_clk104(unsigned char* data, uint16_t count, uint16_t flags)  // NOLINT(readability-make-member-function-const)
{
    i2c_msg m{};
    m.addr = 0x2f;
    m.flags = flags;
    m.len = count;
    m.buf = data;
    i2c_rdwr_ioctl_data x{&m, 1};
    int r;
    do
        {
            r = ioctl(clk104_i2c_fd_, I2C_RDWR, &x);
        }
    while (r < 0 && errno == EINTR);
    if (r < 0)
        {
            throw std::runtime_error(std::string("I2C transfer to CLK104 bridge 0x2f failed: ") + std::strerror(errno));
        }
    if (r != 1)
        {
            throw std::runtime_error("Incomplete I2C transfer");
        }
    delay(2);  // Bridge SPI transaction must complete before another command.
}


void ZCU208SignalSourceFPGA::select_mux_input(unsigned input) const
{
    gpio_v2_line_values values{};
    values.mask = 3;
    values.bits = input;
    if (ioctl(clk104_mux_fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) < 0)
        {
            throw std::system_error(errno, std::generic_category(), "Selecting CLK104 U12 readback input");
        }
}


unsigned ZCU208SignalSourceFPGA::selected_mux_input() const
{
    gpio_v2_line_values values{};
    values.mask = 3;
    if (ioctl(clk104_mux_fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &values) < 0)
        {
            throw std::system_error(errno, std::generic_category(), "Reading CLK104 U12 GPIOs");
        }
    return values.bits & values.mask;
}


// Try the nominal U12 input first. Only the return path changes during
// discovery: every SPI transaction is a read addressed to LMK SS1.
void ZCU208SignalSourceFPGA::select_lmk_readback()
{
    std::ostringstream results;
    for (unsigned input : {2U, 1U, 3U, 0U})
        {
            select_mux_input(input);
            delay(2);
            const auto high = read_register(true, 0x004);
            const auto low = read_register(true, 0x005);
            const auto id = (high << 8) | low;
            results << " U12[" << input << "]=0x" << std::hex << id;
            if (id == 0xd05b)
                {
                    std::cout << "LMK04828 product ID probe:" << results.str() << std::endl;
                    return;  // Keep the matching path selected for register verification.
                }
        }
    // TI LMK04828 table 63: select logic low on STATUS_LD1, then invert
    // the push-pull driver. Sample MISO without relying on SPI ID decoding.
    // Only change the status pin, and restore its profile on every exit.
    constexpr uint32_t status_readback = 0x015f3b;
    try
        {
            for (const auto word : {0x015f03U, 0x015f04U})
                {
                    write_register(0x02, word);
                    results << (word == 0x015f03U ? " STATUS_LD1 low:" : " STATUS_LD1 high:");
                    for (unsigned input = 0; input < 4; ++input)
                        {
                            select_mux_input(input);
                            delay(2);
                            const auto gpio = selected_mux_input();
                            const auto sample = read_register(true, 0x004);
                            results << " U12[" << input << ",GPIO=" << gpio << "]=0x" << sample;
                        }
                }
        }
    catch (...)
        {
            write_register(0x02, status_readback);
            throw;
        }
    write_register(0x02, status_readback);
    throw std::runtime_error("LMK04828 product ID readback failed (expected 0xd05b)." + results.str());
}


void ZCU208SignalSourceFPGA::write_register(unsigned char select, uint32_t word)
{
    unsigned char b[] = {select, static_cast<unsigned char>(word >> 16),
        static_cast<unsigned char>(word >> 8), static_cast<unsigned char>(word)};
    transfer_clk104(b, 4);
}


uint16_t ZCU208SignalSourceFPGA::read_register(bool lmk, unsigned address)
{
    // SC18IS602B buffers the three simultaneous MISO bytes. Finish
    // the command with STOP before fetching the buffer in a separate read.
    write_register(lmk ? 0x02 : 0x08, 0x800000U | (address << (lmk ? 8 : 16)));
    unsigned char reply[3]{};
    transfer_clk104(reply, sizeof(reply), I2C_M_RD);
    return lmk ? reply[2] : (reply[1] << 8) | reply[2];
}


// LMK04828 readback verification masks exclude reset bits, reserved bits and fixed register writes.
uint16_t ZCU208SignalSourceFPGA::lmk_mask(unsigned address)
{
    if (address == 0)
        {
            return 0x10;
        }
    if (address == 2)
        {
            return 0x01;
        }
    if (address >= 0x100 && address < 0x138)
        {
            constexpr uint8_t output[] = {0x7f, 0xff, 0, 0xff, 0x7f, 0x1f, 0xff, 0xff};
            return output[address % 8];
        }
    if (address >= 0x138 && address <= 0x16e)
        {
            return LMK_REGISTER_MASKS[address - 0x138];
        }
    if (address == 0x173)
        {
            return 0x60;
        }
    if (address == 0x17c || address == 0x17d)
        {
            return 0xff;
        }
    return 0;
}


void ZCU208SignalSourceFPGA::verify_registers(const std::vector<uint32_t>& words, bool lmk)
{
    const unsigned shift = lmk ? 8 : 16;
    // Reset and calibration sequences write R0 repeatedly. Only the last
    // value is persistent. All other addresses occur once in these profiles.
    bool checked_zero = false;
    for (auto it = words.rbegin(); it != words.rend(); ++it)
        {
            const unsigned address = *it >> shift;
            if (address == 0 && checked_zero)
                {
                    continue;
                }
            if (address == 0)
                {
                    checked_zero = true;
                }
            if (!lmk && address >= std::size(LMX_REGISTER_MASKS))
                {
                    throw std::logic_error("Missing LMX2594 readback mask");
                }
            const auto mask = lmk ? lmk_mask(address) : LMX_REGISTER_MASKS[address];
            if (!mask)
                {
                    continue;
                }
            const auto expected = *it & mask;
            const auto actual = read_register(lmk, address);
            if ((actual & mask) != expected)
                {
                    std::ostringstream error;
                    error << (lmk ? "LMK04828" : "ADC LMX2594") << " register 0x" << std::hex
                          << address << " mismatch, mask 0x" << mask << ", expected 0x"
                          << expected << ", read 0x" << (actual & mask);
                    throw std::runtime_error(error.str());
                }
        }
}


void ZCU208SignalSourceFPGA::wait_for_lmk_lock()
{
    // TI LMK04828 tables 81-82: bit 1 is live lock, bit 2 is sticky loss.
    // For valid PLL2 readback, route PLL2 DLD (mux code 2) to STATUS_LD2.
    // STATUS_LD1 must remain available for SPI readback.
    constexpr uint16_t LOCK_MASK = 0x02;
    const auto saved = read_register(true, 0x16e);
    const auto pll2_output = (2U << 3) | (saved & 0x07U);
    try
        {
            write_register(0x02, 0x016e00U | pll2_output);
            if (read_register(true, 0x16e) != pll2_output)
                {
                    throw std::runtime_error("Cannot select LMK04828 PLL2 lock indication on STATUS_LD2");
                }

            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            unsigned consecutive = 0;
            while (true)
                {
                    const auto pll1 = read_register(true, 0x182);
                    const auto pll2 = read_register(true, 0x183);
                    const bool locked = (pll1 & LOCK_MASK) && (pll2 & LOCK_MASK);
                    consecutive = locked ? consecutive + 1 : 0;
                    if (consecutive == 2)
                        {
                            break;
                        }
                    if (std::chrono::steady_clock::now() >= deadline)
                        {
                            std::ostringstream error;
                            error << "LMK04828 lock timeout after 5 s, PLL1 (0x182)=0x" << std::hex
                                  << pll1 << ", PLL2 (0x183)=0x" << pll2 << " (bit 1 indicates lock)";
                            // TI tables 83 and 85. LOS bits are invalid with the bipolar input profile.
                            try
                                {
                                    const auto selection = read_register(true, 0x184);
                                    const auto holdover = read_register(true, 0x188);
                                    const auto inputs = read_register(true, 0x146);
                                    const auto mode = read_register(true, 0x147);
                                    error << ", 0x146=0x" << inputs << ", 0x147=0x" << mode
                                          << ", 0x184=0x" << selection << ", 0x188=0x" << holdover
                                          << ", requested CLKin" << ((mode >> 4) & 7U)
                                          << ", selected CLKin[2:0]=" << ((selection >> 5) & 1U)
                                          << ((selection >> 4) & 1U) << ((selection >> 3) & 1U)
                                          << ", holdover=" << ((holdover & 0x10U) ? "active" : "inactive");
                                }
                            catch (const std::exception& e)
                                {
                                    error << ", reference diagnostics failed: " << e.what();
                                }
                            throw std::runtime_error(error.str());
                        }
                    delay(10);
                }
        }
    catch (...)
        {
            try
                {
                    write_register(0x02, 0x016e00U | saved);
                }
            catch (const std::exception& e)
                {
                    LOG(WARNING) << "Cannot restore LMK STATUS_LD2: " << e.what();
                }
            throw;
        }
    write_register(0x02, 0x016e00U | saved);
    if (read_register(true, 0x16e) != saved)
        {
            throw std::runtime_error("Failed to restore LMK04828 STATUS_LD2");
        }
    std::cout << "LMK04828 PLL1 and PLL2 locked.\n";
}


void ZCU208SignalSourceFPGA::wait_for_lmx_lock()
{
    // TI LMX2594 R110[10:9]: only rb_LD_VTUNE = 2 indicates lock.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    unsigned consecutive = 0;
    while (true)
        {
            const auto status = read_register(false, 110);
            const auto vtune = (status >> 9) & 0x03U;
            consecutive = vtune == 2 ? consecutive + 1 : 0;
            if (consecutive == 2)
                {
                    return;
                }
            if (std::chrono::steady_clock::now() >= deadline)
                {
                    std::ostringstream error;
                    error << "ADC LMX2594 lock timeout after 1 s, rb_LD_VTUNE=" << vtune
                          << " (expected 2), R110=0x" << std::hex << status;
                    throw std::runtime_error(error.str());
                }
            delay(10);
        }
}


ZCU208SignalSourceFPGA::ClockPlan ZCU208SignalSourceFPGA::compute_clock_plan(
    uint64_t reference_frequency_hz, uint64_t sampling_frequency_hz, uint32_t reference_input)
{
    constexpr uint64_t vcxo_hz = 160000000;
    constexpr uint64_t lmx_reference_hz = 160000000;
    constexpr uint64_t max_divider = 0x3FFF;
    if (reference_frequency_hz < 1000000 || reference_frequency_hz > 500000000 || reference_input > 2)
        {
            throw std::invalid_argument("CLK104 requires a 1-500 MHz reference on CLKin0, CLKin1 or CLKin2");
        }
    if (sampling_frequency_hz < 1000000000ULL || sampling_frequency_hz > 5000000000ULL)
        {
            throw std::invalid_argument("ZCU208 ADC sampling frequency must be between 1 GHz and 5 GHz");
        }

    ClockPlan plan{};
    plan.reference_frequency_hz = reference_frequency_hz;
    plan.sampling_frequency_hz = sampling_frequency_hz;
    plan.reference_input = reference_input;
    // Reduce reference/R = VCXO/N, then scale both dividers to keep PLL1's
    // PFD at or below the original 80 kHz. Use integer-Hz arithmetic throughout.
    const auto common_hz = std::gcd(reference_frequency_hz, vcxo_hz);
    const auto base_r = reference_frequency_hz / common_hz;
    const auto base_n = vcxo_hz / common_hz;
    const auto max_scale = std::min(max_divider / base_r, max_divider / base_n);
    for (uint64_t scale = (common_hz + 79999) / 80000; scale <= max_scale; ++scale)
        {
            if (common_hz % scale == 0 && common_hz / scale >= 10000)
                {
                    plan.pll1_r = base_r * scale;
                    plan.pll1_n = base_n * scale;
                    plan.pll1_pfd_hz = common_hz / scale;
                    break;
                }
        }
    if (plan.pll1_r == 0)
        {
            throw std::invalid_argument("Reference cannot lock the 160 MHz VCXO with 14-bit dividers and a 10-80 kHz PLL1 PFD");
        }

    // TI LMX2594 tables 2 and 8: legal channel dividers, VCO limits and
    // integer-N delay selection. Prefer the lowest divider giving an exact N.
    constexpr uint32_t channel_dividers[] = {2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 72, 96, 128, 192, 256, 384, 512, 768};
    uint32_t channel_code = 0;
    for (const auto divider : channel_dividers)
        {
            const auto vco_hz = sampling_frequency_hz * divider;
            const uint64_t max_vco_hz = divider <= 6 ? 15000000000ULL : 11500000000ULL;
            if (vco_hz >= 7500000000ULL && vco_hz <= max_vco_hz && vco_hz % lmx_reference_hz == 0)
                {
                    plan.lmx_n = vco_hz / lmx_reference_hz;
                    plan.lmx_channel_divider = divider;
                    plan.lmx_vco_hz = vco_hz;
                    break;
                }
            ++channel_code;
        }
    if (plan.lmx_channel_divider == 0)
        {
            throw std::invalid_argument(
                "Sampling frequency has no exact integer-N LMX plan with a 160 MHz reference. "
                "Use a multiple of 20 MHz (1 to 1.42 GHz), 40 MHz (1.88 to 3.72 GHz) "
                "or 80 MHz (1.44 to 1.84 GHz and 3.76 to 4.96 GHz)");
        }
    const uint32_t pfd_delay = plan.lmx_vco_hz <= 12500000000ULL ? 1 : 2;
    const uint32_t min_n = pfd_delay == 1 ? 28 : 32;
    if (plan.lmx_n < min_n || plan.lmx_n > 0x7FFFF)
        {
            throw std::invalid_argument("LMX feedback divider is outside the supported integer-N range");
        }

    plan.lmk_registers.reserve(std::size(lmk_profile));
    for (const auto& reg : lmk_profile)
        {
            plan.lmk_registers.push_back((uint32_t{reg.address} << 8) | reg.value);
        }

    plan.lmx_registers.reserve(std::size(lmx_profile));
    for (const auto& reg : lmx_profile)
        {
            plan.lmx_registers.push_back((uint32_t{reg.address} << 16) | reg.value);
        }

    // Change only frequency/input fields; retain fixed bits and write order.
    const auto patch = [](std::vector<uint32_t>& registers, uint32_t address,
                           unsigned shift, uint32_t mask, uint32_t value) {
        bool found = false;
        for (auto& word : registers)
            {
                if (word >> shift == address)
                    {
                        word = (word & ~mask) | (value & mask);
                        found = true;
                    }
            }
        if (!found)
            {
                throw std::logic_error("CLK104 profile is missing a required register");
            }
    };
    const auto r_address = 0x153U + 2 * reference_input;
    patch(plan.lmk_registers, r_address, 8, 0x3F, plan.pll1_r >> 8);
    patch(plan.lmk_registers, r_address + 1, 8, 0xFF, plan.pll1_r);
    patch(plan.lmk_registers, 0x159, 8, 0x3F, plan.pll1_n >> 8);
    patch(plan.lmk_registers, 0x15A, 8, 0xFF, plan.pll1_n);
    // Enable the selected input, preserving the other input enables/types.
    patch(plan.lmk_registers, 0x146, 8, 1U << (3 + reference_input), 1U << (3 + reference_input));
    patch(plan.lmk_registers, 0x147, 8, 0x70, reference_input << 4);
    if (reference_input < 2)
        {
            const auto mux_shift = reference_input * 2;
            patch(plan.lmk_registers, 0x147, 8, 3U << mux_shift, 2U << mux_shift);
        }
    patch(plan.lmx_registers, 34, 16, 0x07, plan.lmx_n >> 16);
    patch(plan.lmx_registers, 36, 16, 0xFFFF, plan.lmx_n);
    patch(plan.lmx_registers, 37, 16, 0x3F00, pfd_delay << 8);
    patch(plan.lmx_registers, 31, 16, 0x4000, plan.lmx_channel_divider > 2 ? 0x4000 : 0);
    patch(plan.lmx_registers, 75, 16, 0x07C0, channel_code << 6);
    return plan;
}


void ZCU208SignalSourceFPGA::print_plan(const ClockPlan& plan)
{
    std::cout << "Reference: " << plan.reference_frequency_hz << " Hz (CLKin" << plan.reference_input << ")\n"
              << "LMK PLL1: R=" << plan.pll1_r << ", N=" << plan.pll1_n
              << ", PFD=" << plan.pll1_pfd_hz << " Hz; VCXO=160 MHz\n"
              << "LMK PLL2: R=2, P=2, N=N_CAL=16; VCO0=2560 MHz\n"
              << "LMK DCLKout0: /16 =160 MHz -> ADC LMX2594\n"
              << "LMX: R_PRE=1, R=1, doubler off, MULT=1; PFD=160 MHz\n"
              << "LMX: integer N=" << plan.lmx_n << ", VCO=" << plan.lmx_vco_hz
              << " Hz, CHDIV=" << plan.lmx_channel_divider << " -> " << plan.sampling_frequency_hz << " Hz\n"
              << "ADC LMX output A: enabled, power code 10; output B: disabled\n"
              << "Connect CLK104 J27/J28 (output A) to ZCU208 J8/J98, matching P/N.\n"
              << "Configure RFDC separately for " << plan.sampling_frequency_hz << " samples/s, PLL bypassed.\n"
              << "PLL1 loop-filter response and lock time must be validated for the selected reference.\n"
              << "This profile changes shared LMK clocks, including PL/DAC references.\n";
}


void ZCU208SignalSourceFPGA::run_dynamic_bit_selection_process()
{
    bool dynamic_bit_selection_active = true;

    while (dynamic_bit_selection_active)
        {
            // setting the bit selection to the top bits
            dynamic_bit_selection_fpga->bit_selection();
            std::this_thread::sleep_for(std::chrono::milliseconds(GAIN_CONTROL_PERIOD_ms));
            std::lock_guard<std::mutex> lock(dynamic_bit_selection_mutex);
            if (enable_dynamic_bit_selection_ == false)
                {
                    dynamic_bit_selection_active = false;
                }
        }
}


void ZCU208SignalSourceFPGA::run_buffer_monitor_process()
{
    bool enable_ovf_check_buffer_monitor_active = true;

    std::this_thread::sleep_for(std::chrono::milliseconds(BUFFER_MONITOR_INITIAL_DELAY_ms));

    while (enable_ovf_check_buffer_monitor_active)
        {
            if (buffer_monitor_fpga->check_buffer_overflow_and_monitor_buffer_status())
                {
                    // If a buffer overflow is detected, the receiver may not function correctly.
                    // This compromises system reliability and can lead to undefined behavior.
                    // To prevent further issues, execution is halted.
                    LOG(FATAL) << "Buffer Overflow Detected – Execution Halted";
                }
            std::this_thread::sleep_for(std::chrono::milliseconds(BUFFER_MONITOR_PERIOD_ms));
            std::lock_guard<std::mutex> lock(buffer_monitor_mutex);
            if (enable_ovf_check_buffer_monitor_active_ == false)
                {
                    enable_ovf_check_buffer_monitor_active = false;
                }
        }
}


void ZCU208SignalSourceFPGA::delay(unsigned ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
