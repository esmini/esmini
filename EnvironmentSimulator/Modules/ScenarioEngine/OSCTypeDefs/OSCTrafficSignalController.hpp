/*
 * esmini - Environment Simulator Minimalistic
 * https://github.com/esmini/esmini
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) partners of Simulation Scenarios
 * https://sites.google.com/view/simulationscenarios
 */

#pragma once

#include "RoadManager.hpp"
#include "logger.hpp"
#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace scenarioengine
{
    class TrafficSignalController
    {
    public:
        struct ActiveBulb
        {
            size_t index;
            double duty_cycle;
            double frequency;
        };

        struct Indication
        {
            bool                    reference = false;
            std::string             name;
            std::vector<ActiveBulb> active_bulbs;
        };

        struct Phase
        {
            std::string               name;
            double                    duration        = 0.0;
            bool                      has_group_state = false;
            Indication                group_state;
            std::map<int, Indication> signal_states;
        };

        explicit TrafficSignalController(std::string name) : name_(std::move(name))
        {
        }

        const std::string& GetName() const
        {
            return name_;
        }

        const std::string& GetCurrentPhase() const
        {
            return phases_.empty() ? empty_string_ : phases_[current_phase_].name;
        }

        void AddSignal(int id, roadmanager::TrafficLight* signal)
        {
            signals_.emplace_back(id, signal);
        }

        void AddPhase(Phase phase)
        {
            if (std::any_of(phases_.begin(), phases_.end(), [&phase](const Phase& existing) { return existing.name == phase.name; }))
            {
                LOG_ERROR_AND_QUIT("Duplicate phase '{}' in traffic signal controller '{}'", phase.name, name_);
            }
            phases_.push_back(std::move(phase));
        }

        bool SetPhase(const std::string& name)
        {
            auto phase = std::find_if(phases_.begin(), phases_.end(), [&name](const Phase& candidate) { return candidate.name == name; });
            if (phase == phases_.end())
            {
                LOG_ERROR_AND_QUIT("Traffic signal controller '{}' has no phase '{}'", name_, name);
                return false;
            }

            current_phase_  = static_cast<size_t>(phase - phases_.begin());
            time_remaining_ = phases_[current_phase_].duration;
            ApplyPhase(phases_[current_phase_]);
            return true;
        }

        void Step(double dt)
        {
            if (phases_.empty() || phases_[current_phase_].duration <= 0.0 || dt <= 0.0)
            {
                return;
            }

            while (dt >= time_remaining_)
            {
                dt -= time_remaining_;
                current_phase_  = (current_phase_ + 1) % phases_.size();
                time_remaining_ = phases_[current_phase_].duration;
                ApplyPhase(phases_[current_phase_]);
                if (time_remaining_ <= 0.0)
                {
                    return;
                }
            }
            time_remaining_ -= dt;
        }

    private:
        std::string                                             name_;
        std::vector<std::pair<int, roadmanager::TrafficLight*>> signals_;
        std::vector<Phase>                                      phases_;
        size_t                                                  current_phase_  = 0;
        double                                                  time_remaining_ = 0.0;
        const std::string                                       empty_string_;

        void ApplyIndication(roadmanager::TrafficLight* signal, const Indication& indication)
        {
            if (indication.reference)
            {
                signal->ApplyIndication(indication.name);
                return;
            }

            std::vector<std::string> state(signal->GetNrLamps(), "off");
            for (const ActiveBulb& bulb : indication.active_bulbs)
            {
                if (bulb.index >= state.size())
                {
                    LOG_ERROR_AND_QUIT("Active bulb index {} is out of range for traffic signal {}", bulb.index, signal->GetId());
                }
                state[bulb.index] = bulb.frequency > 0.0 && bulb.duty_cycle < 1.0 ? "flashing" : "on";
            }

            std::string value;
            for (const std::string& bulb_state : state)
            {
                if (!value.empty())
                {
                    value += ';';
                }
                value += bulb_state;
            }
            signal->UpdateState(value);
            signal->SetHasOSCAction(true);
        }

        void ApplyPhase(const Phase& phase)
        {
            for (const auto& entry : signals_)
            {
                auto signal_state = phase.signal_states.find(entry.first);
                if (signal_state != phase.signal_states.end())
                {
                    ApplyIndication(entry.second, signal_state->second);
                }
                else if (phase.has_group_state)
                {
                    ApplyIndication(entry.second, phase.group_state);
                }
            }
        }
    };
}  // namespace scenarioengine
