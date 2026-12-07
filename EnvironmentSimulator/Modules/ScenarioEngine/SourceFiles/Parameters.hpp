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

#include <string.h>
#include "pugixml.hpp"
#include "OSCParameterDeclarations.hpp"
#include "OSCCommon.hpp"
#include <string>
#include <utility>
#include <vector>
#include <stack>
#include <type_traits>

namespace scenarioengine
{
#define PARAMETER_PREFIX '$'

    // Constraints of one ConstraintGroup, evaluated with AND: (rule, value) pairs
    using ConstraintGroup = std::vector<std::pair<Rule, std::string>>;

    class Parameters
    {
        using ParameterType   = OSCParameterDeclarations::ParameterType;
        using ParameterStruct = OSCParameterDeclarations::ParameterStruct;

        template <typename T>
        static constexpr ParameterType ParameterTypeFor()
        {
            // is_same_v deduces if two types are same at compile-time
            if constexpr (std::is_same_v<T, int>)
            {
                return ParameterType::PARAM_TYPE_INTEGER;
            }
            else if constexpr (std::is_same_v<T, double>)
            {
                return ParameterType::PARAM_TYPE_DOUBLE;
            }
            else if constexpr (std::is_same_v<T, std::string> || std::is_same_v<T, const char*> || std::is_same_v<T, char*>)
            {
                return ParameterType::PARAM_TYPE_STRING;
            }
            else if constexpr (std::is_same_v<T, bool>)
            {
                return ParameterType::PARAM_TYPE_BOOL;
            }
            else if constexpr (std::is_same_v<T, unsigned int>)
            {
                return ParameterType::PARAM_TYPE_UNSIGNED_INT;
            }
            else if constexpr (std::is_same_v<T, unsigned short>)
            {
                return ParameterType::PARAM_TYPE_UNSIGNED_SHORT;
            }
            else
            {
                return ParameterType::PARAM_TYPE_NONE;
            }
        }

    public:
        Parameters()
        {
        }
        std::stack<int>              paramDeclarationsSize_;  // original size first, then additional layered parameter declarations
        std::vector<ParameterStruct> catalog_param_assignments;
        OSCParameterDeclarations     parameterDeclarations_;

        // ParameterDeclarations
        void parseGlobalParameterDeclarations(pugi::xml_node osc_root);
        void parseParameterDeclarations(pugi::xml_node declarationsNode, OSCParameterDeclarations* pd);
        void validateValueConstraints(pugi::xml_node declarationsNode);
        bool NearestInGroup(const ConstraintGroup& group, double current, bool is_integer, double min_allowed, double& result);
        bool SnapNumeric(const std::vector<ConstraintGroup>& groups, double current, bool is_integer, double min_allowed, double& result);
        bool SnapDiscrete(const std::vector<ConstraintGroup>& groups, bool is_bool, std::string& result);

        std::string getParameter(std::string name);

        ParameterStruct* getParameterEntry(std::string name);
        int              setParameter(std::string name, std::string value);
        void             addParameterDeclarations(pugi::xml_node xml_node);
        void             CreateRestorePoint();
        void             RestoreParameterDeclarations();  // To what it was before addParameterDeclarations

        int         GetNumberOfParameters();
        const char* GetParameterName(int index, ParameterType* type);
        int         setParameterValueByString(std::string name, std::string value);
        std::string ResolveParametersInString(std::string str);

        // Use always this method when reading attributes, it will resolve any variables
        std::string ReadAttribute(pugi::xml_node, std::string attribute_name, bool required = false);

        // bool CheckAttribute(pugi::xml_node, std::string attribute);

        // Will clear all parameter declarations and assignements
        void Clear();

        // Log current set of parameter names and values
        void Print(std::string typestr);

        // getParameterValue is generated only if not PARAM_TYPE_NONE or T == char* (which would be risky to pass...).
        // ...int> is just template mechanism to enforce the rule. ...= 0 means callers doesn't need to supply it.
        template <typename T, std::enable_if_t<ParameterTypeFor<T>() != ParameterType::PARAM_TYPE_NONE && !std::is_same_v<T, char*>, int> = 0>
        int getParameterValue(const std::string& name, T& value)
        {
            const ParameterStruct* ps = getParameterEntry(name);
            if (!ps || (ps->type != ParameterTypeFor<T>() &&
                        !(ParameterTypeFor<T>() == ParameterType::PARAM_TYPE_STRING && ps->type == ParameterType::PARAM_TYPE_DATETIME)))
            {
                return -1;
            }
            // We request a value as const char*, only allowed it ps->value contains a string
            if constexpr (std::is_same_v<T, const char*>)
            {
                // holds_alternative checks if a std::variant holds that particular type, if yes returns true, else false
                if (!std::holds_alternative<std::string>(ps->value))
                {
                    return -1;
                }
                value = ps->str_value.c_str();
            }
            else
            {
                const T* stored = std::get_if<T>(&ps->value);
                if (!stored)
                {
                    return -1;
                }
                value = *stored;
            }
            return 0;
        }

        // Same template syntax as getParameterValue
        template <typename T, std::enable_if_t<ParameterTypeFor<T>() != ParameterType::PARAM_TYPE_NONE, int> = 0>
        int setParameterValue(std::string name, T value)
        {
            ParameterStruct* ps = getParameterEntry(name);
            if (!ps || (ps->type != ParameterTypeFor<T>() &&
                        !(ParameterTypeFor<T>() == ParameterType::PARAM_TYPE_STRING && ps->type == ParameterType::PARAM_TYPE_DATETIME)))
            {
                return -1;
            }

            if constexpr (std::is_same_v<T, const char*> || std::is_same_v<T, char*>)
            {
                // If value == nullptr we return -1, else we convert value to std::string and calls templated function of std::string
                return value ? setParameterValue(name, std::string(value)) : -1;
            }
            else
            {
                if constexpr (std::is_same_v<T, std::string>)
                {
                    if (ps->type == ParameterType::PARAM_TYPE_DATETIME)
                    {
                        return setParameterValueByString(name, value);
                    }
                }
                ps->value = value;
                if constexpr (std::is_same_v<T, std::string>)
                {
                    ps->str_value = value;
                }
                else if constexpr (std::is_same_v<T, bool>)
                {
                    ps->str_value = value ? "true" : "false";
                }
                else
                {
                    ps->str_value = std::to_string(value);
                }
                ps->dirty = true;
                return 0;
            }
        }
    };
}  // namespace scenarioengine
