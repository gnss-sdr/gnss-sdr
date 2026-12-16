/*!
 * \file configuration_interface.h
 * \brief This class represents an interface to configuration parameters.
 * \author Carlos Aviles, 2010. carlos.avilesr(at)googlemail.com
 *
 * The interface defines an accessor method that gets a parameter name as input
 * and returns the value of this parameter, a string, as output.
 * Property names are defined here. This is an abstract class for interfaces.
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * Copyright (C) 2010-2020  (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#ifndef GNSS_SDR_CONFIGURATION_INTERFACE_H
#define GNSS_SDR_CONFIGURATION_INTERFACE_H

#include <cstdint>
#include <string>

/** \addtogroup Core
 * \{ */
/** \addtogroup GNSS_Block_Interfaces
 * \{ */


/*!
 * \brief This abstract class represents an interface to configuration parameters.
 *
 * The interface defines an accessor method that gets a parameter name as input
 * and returns the value of this parameter, a string, as output.
 * Property names are defined here. This is an abstract class for interfaces.
 * Since all its methods are virtual,
 * this class cannot be instantiated directly, and a subclass can only be
 * instantiated directly if all inherited pure virtual methods have been
 * implemented by that class or a parent class.
 */
class ConfigurationInterface
{
public:
    virtual ~ConfigurationInterface() = default;
    virtual std::string property(std::string property_name, std::string default_value) const = 0;
    virtual bool property(std::string property_name, bool default_value) const = 0;
    virtual int64_t property(std::string property_name, int64_t default_value) const = 0;
    virtual uint64_t property(std::string property_name, uint64_t default_value) const = 0;
    virtual int32_t property(std::string property_name, int32_t default_value) const = 0;
    virtual uint32_t property(std::string property_name, uint32_t default_value) const = 0;
    virtual int16_t property(std::string property_name, int16_t default_value) const = 0;
    virtual uint16_t property(std::string property_name, uint16_t default_value) const = 0;
    virtual float property(std::string property_name, float default_value) const = 0;
    virtual double property(std::string property_name, double default_value) const = 0;
    virtual void set_property(std::string property_name, std::string value) = 0;
    virtual bool is_present(const std::string& property_name) const = 0;

    /*!
     * \brief Returns the path of an output file or directory. Relative paths
     * are placed under GNSS-SDR.output_path, if set.
     */
    std::string output_path(const std::string& property_name, const std::string& default_value) const
    {
        std::string path = property(property_name, default_value);
        std::string root = property("GNSS-SDR.output_path", std::string("."));
        while (root.size() > 1 && root.back() == '/')
            {
                root.erase(root.size() - 1);
            }
        if (path.empty() || path.front() == '/' || root.empty() || root == ".")
            {
                return path;
            }
        while (path.compare(0, 2, "./") == 0)
            {
                path.erase(0, 2);
            }
        if (path.empty() || path == ".")
            {
                return root;
            }
        return root + '/' + path;
    }

    /*!
     * \brief Returns whether a file output is enabled. File outputs are
     * disabled if GNSS-SDR.output_path cannot be used.
     */
    bool output_enabled(const std::string& property_name, bool default_value) const
    {
        return property("GNSS-SDR.output_path_usable", true) && property(property_name, default_value);
    }
};


/** \} */
/** \} */
#endif  // GNSS_SDR_CONFIGURATION_INTERFACE_H
