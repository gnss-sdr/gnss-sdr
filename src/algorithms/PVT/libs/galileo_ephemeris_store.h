/*!
 * \file galileo_ephemeris_store.h
 * \brief Source-aware storage for Galileo I/NAV and F/NAV ephemerides
 * \author Carles Fernandez-Prades, 2026. cfernandez(at)cttc.es
 *
 * -----------------------------------------------------------------------------
 *
 * GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
 * This file is part of GNSS-SDR.
 *
 * SPDX-FileCopyrightText: 2026 (see AUTHORS file for a list of contributors)
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * -----------------------------------------------------------------------------
 */

#ifndef GNSS_SDR_GALILEO_EPHEMERIS_STORE_H
#define GNSS_SDR_GALILEO_EPHEMERIS_STORE_H

#include "galileo_ephemeris.h"
#include <map>
#include <utility>


class Galileo_Ephemeris_Store
{
public:
    using Ephemeris_Map = std::map<int, Galileo_Ephemeris>;

    bool insert(const Galileo_Ephemeris& ephemeris)
    {
        Ephemeris_Map* destination = mutable_map(ephemeris.nav_message_type);
        if (destination == nullptr)
            {
                return false;
            }
        const auto prn = static_cast<int>(ephemeris.PRN);
        if (ephemeris.nav_message_type == Galileo_Nav_Message_Type::INAV)
            {
                // Galileo HAS corrections refer to an I/NAV issue of data and
                // follow an update of the broadcast ephemeris with some delay:
                // retain the issue that is replaced
                const auto current = destination->find(prn);
                if (current != destination->cend() && current->second.IOD_ephemeris != ephemeris.IOD_ephemeris)
                    {
                        d_previous_inav_ephemeris_map[prn] = current->second;
                    }
            }
        (*destination)[prn] = ephemeris;
        return true;
    }

    //! I/NAV ephemeris of a satellite with a given issue of data: the current
    //! one or the one it replaced. Returns nullptr if there is none.
    const Galileo_Ephemeris* find_inav_issue(int prn, int iod_ephemeris) const
    {
        const auto current = d_inav_ephemeris_map.find(prn);
        if (current != d_inav_ephemeris_map.cend() && current->second.IOD_ephemeris == iod_ephemeris)
            {
                return &current->second;
            }
        const auto previous = d_previous_inav_ephemeris_map.find(prn);
        if (previous != d_previous_inav_ephemeris_map.cend() && previous->second.IOD_ephemeris == iod_ephemeris)
            {
                return &previous->second;
            }
        return nullptr;
    }

    //! I/NAV ephemeris of a satellite whose issue of data ends in the given
    //! eight bits, which is how IGS SSR identifies it: the current one or the
    //! one it replaced. Returns nullptr if there is none.
    const Galileo_Ephemeris* find_inav_issue_lsb(int prn, int iod_ephemeris_lsb) const
    {
        const auto current = d_inav_ephemeris_map.find(prn);
        if (current != d_inav_ephemeris_map.cend() && (current->second.IOD_ephemeris & 0xFF) == iod_ephemeris_lsb)
            {
                return &current->second;
            }
        const auto previous = d_previous_inav_ephemeris_map.find(prn);
        if (previous != d_previous_inav_ephemeris_map.cend() && (previous->second.IOD_ephemeris & 0xFF) == iod_ephemeris_lsb)
            {
                return &previous->second;
            }
        return nullptr;
    }

    const Galileo_Ephemeris* find(int prn, Galileo_Nav_Message_Type source) const
    {
        const Ephemeris_Map* source_map = map(source);
        if (source_map == nullptr)
            {
                return nullptr;
            }
        const auto ephemeris = source_map->find(prn);
        return ephemeris == source_map->cend() ? nullptr : &ephemeris->second;
    }

    const Ephemeris_Map& inav() const
    {
        return d_inav_ephemeris_map;
    }

    Ephemeris_Map& inav()
    {
        return d_inav_ephemeris_map;
    }

    const Ephemeris_Map& previous_inav() const
    {
        return d_previous_inav_ephemeris_map;
    }

    const Ephemeris_Map& fnav() const
    {
        return d_fnav_ephemeris_map;
    }

    Ephemeris_Map& fnav()
    {
        return d_fnav_ephemeris_map;
    }

    const Ephemeris_Map& by_source(Galileo_Nav_Message_Type source) const
    {
        static const Ephemeris_Map empty_ephemeris_map;
        const Ephemeris_Map* source_map = map(source);
        return source_map == nullptr ? empty_ephemeris_map : *source_map;
    }

    Ephemeris_Map combined_view(Galileo_Nav_Message_Type preferred_source) const
    {
        Ephemeris_Map result;
        const Ephemeris_Map& secondary = preferred_source == Galileo_Nav_Message_Type::FNAV ? d_inav_ephemeris_map : d_fnav_ephemeris_map;
        const Ephemeris_Map& preferred = preferred_source == Galileo_Nav_Message_Type::FNAV ? d_fnav_ephemeris_map : d_inav_ephemeris_map;
        result.insert(secondary.cbegin(), secondary.cend());
        for (const auto& ephemeris : preferred)
            {
                Galileo_Ephemeris merged = ephemeris.second;
                // F/NAV never carries E1B_HS/E1B_DVS/E5b_HS/E5b_DVS (I/NAV-only),
                // and vice versa for E5a_HS/E5a_DVS -- those default to "0 == OK"
                // instead of the real value, so fill them in from the secondary
                // source when available rather than leaving the default.
                const auto secondary_it = secondary.find(ephemeris.first);
                if (secondary_it != secondary.cend())
                    {
                        if (preferred_source == Galileo_Nav_Message_Type::FNAV)
                            {
                                merged.E1B_HS = secondary_it->second.E1B_HS;
                                merged.E1B_DVS = secondary_it->second.E1B_DVS;
                                merged.E5b_HS = secondary_it->second.E5b_HS;
                                merged.E5b_DVS = secondary_it->second.E5b_DVS;
                            }
                        else
                            {
                                merged.E5a_HS = secondary_it->second.E5a_HS;
                                merged.E5a_DVS = secondary_it->second.E5a_DVS;
                            }
                    }
                result[ephemeris.first] = std::move(merged);
            }
        return result;
    }

    bool empty() const
    {
        return d_inav_ephemeris_map.empty() && d_fnav_ephemeris_map.empty();
    }

    void clear()
    {
        d_inav_ephemeris_map.clear();
        d_fnav_ephemeris_map.clear();
        d_previous_inav_ephemeris_map.clear();
    }

private:
    const Ephemeris_Map* map(Galileo_Nav_Message_Type source) const
    {
        if (source == Galileo_Nav_Message_Type::INAV)
            {
                return &d_inav_ephemeris_map;
            }
        if (source == Galileo_Nav_Message_Type::FNAV)
            {
                return &d_fnav_ephemeris_map;
            }
        return nullptr;
    }

    Ephemeris_Map* mutable_map(Galileo_Nav_Message_Type source)
    {
        if (source == Galileo_Nav_Message_Type::INAV)
            {
                return &d_inav_ephemeris_map;
            }
        if (source == Galileo_Nav_Message_Type::FNAV)
            {
                return &d_fnav_ephemeris_map;
            }
        return nullptr;
    }

    Ephemeris_Map d_inav_ephemeris_map;
    Ephemeris_Map d_fnav_ephemeris_map;
    Ephemeris_Map d_previous_inav_ephemeris_map;  // I/NAV issue replaced by the current one
};

#endif  // GNSS_SDR_GALILEO_EPHEMERIS_STORE_H
