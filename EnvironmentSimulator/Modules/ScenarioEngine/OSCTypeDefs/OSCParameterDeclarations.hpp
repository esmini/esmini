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

#include <iostream>
#include <string>
#include <variant>
#include <vector>

#include "CommonMini.hpp"

namespace scenarioengine
{
    class OSCParameterDeclarations
    {
    public:
        enum class ParameterType
        {
            PARAM_TYPE_NONE,
            PARAM_TYPE_INTEGER,
            PARAM_TYPE_DOUBLE,
            PARAM_TYPE_STRING,
            PARAM_TYPE_BOOL,
            PARAM_TYPE_DATETIME,
            PARAM_TYPE_UNSIGNED_INT,
            PARAM_TYPE_UNSIGNED_SHORT
        };

        // std::monostate is like a nullptr but in a variant
        using ParameterValue = std::variant<std::monostate, int, double, std::string, bool, unsigned int, unsigned short>;

        struct ParameterStruct
        {
            std::string    name;
            ParameterType  type = ParameterType::PARAM_TYPE_NONE;
            ParameterValue value;
            std::string    str_value;
            bool           variable = false;
            bool           dirty    = false;
        };

        std::vector<ParameterStruct> Parameter;

        void* getValueFromStruct(ParameterStruct* p)
        {
            // If the value is uninitialized, return nullptr, else return deduced value
            if (std::holds_alternative<std::monostate>(p->value))
            {
                return nullptr;
            }
            return std::visit([](auto& val) { return static_cast<void*>(&val); }, p->value);
        }
    };

}  // namespace scenarioengine
