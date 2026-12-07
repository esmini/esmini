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

#include "Parameters.hpp"
#include "OSCCommon.hpp"
#include "OSCCondition.hpp"
#include "ScenarioReader.hpp"
#include "simple_expr.h"
#include "logger.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

using namespace scenarioengine;

constexpr double SNAP_OPEN_BOUND_STEP = 1e-3;

static int SetParameterFromString(OSCParameterDeclarations::ParameterStruct& param, const std::string& value)
{
    switch (param.type)
    {
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_INTEGER:
            param.value = strtoi(value);
            break;
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE:
            param.value = strtod(value);
            break;
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_STRING:
            param.value = value;
            break;
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_BOOL:
            param.value = value == "true";
            break;
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DATETIME:
        {
            int64_t seconds = 0;
            if (!ParseDateTimeToUTC(value, seconds))
            {
                LOG_ERROR("Invalid dateTime value: {}", value);
                return -1;
            }
            param.value = value;
            break;
        }
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_INT:
            param.value = strtoui(value);
            break;
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_SHORT:
            param.value = strtous(value);
            break;
        default:
            LOG_ERROR("Unexpected type: {}", param.type);
            return -1;
    }

    param.str_value = value;
    return 0;
}

void Parameters::addParameterDeclarations(pugi::xml_node xml_node)
{
    paramDeclarationsSize_.push(static_cast<int>(parameterDeclarations_.Parameter.size()));
    parseParameterDeclarations(xml_node, &parameterDeclarations_);
    validateValueConstraints(xml_node);
}

void Parameters::parseGlobalParameterDeclarations(pugi::xml_node osc_root)
{
    if (parameterDeclarations_.Parameter.size() != 0)
    {
        LOG_INFO("ParameterDeclarations contains parameters with modified values, all parameters and variables will be re-evaluated");
    }

    parseParameterDeclarations(osc_root, &parameterDeclarations_);
}

void Parameters::CreateRestorePoint()
{
    paramDeclarationsSize_.push(static_cast<int>(parameterDeclarations_.Parameter.size()));
}

void Parameters::RestoreParameterDeclarations()
{
    if (!paramDeclarationsSize_.empty())
    {
        parameterDeclarations_.Parameter.erase(
            parameterDeclarations_.Parameter.begin(),
            parameterDeclarations_.Parameter.begin() + static_cast<int>(parameterDeclarations_.Parameter.size()) - paramDeclarationsSize_.top());
        paramDeclarationsSize_.pop();
        catalog_param_assignments.clear();
    }
    else
    {
        LOG_ERROR("Unexpected empty parameterdeclaration counter, can't clear local declarations");
    }
}

int Parameters::setParameter(std::string name, std::string value)
{
    // If string already present in parameterDeclaration
    for (size_t i = 0; i < parameterDeclarations_.Parameter.size(); i++)
    {
        if (PARAMETER_PREFIX + parameterDeclarations_.Parameter[i].name == name ||  // parameter names should not include prefix
            parameterDeclarations_.Parameter[i].name == name)                       // But support also parameter name including prefix
        {
            return SetParameterFromString(parameterDeclarations_.Parameter[i], value);
        }
    }

    return -1;
}

std::string Parameters::getParameter(std::string name)
{
    // If string already present in parameterDeclaration
    const std::vector<OSCParameterDeclarations::ParameterStruct>& parameters = ScenarioReader::parameters.parameterDeclarations_.Parameter;
    for (size_t i = 0; i < parameters.size(); i++)
    {
        if (PARAMETER_PREFIX + parameters[i].name == name ||  // parameter names should not include prefix
            parameters[i].name == name)                       // But support also parameter name including prefix
        {
            return parameters[i].str_value;
        }
    }
    LOG_ERROR_AND_QUIT("Failed to resolve parameter {}", name);

    return "";  // will not be reached, but added to avoid compiler warning
}

OSCParameterDeclarations::ParameterStruct* Parameters::getParameterEntry(std::string name)
{
    // If string already present in parameterDeclaration
    for (size_t i = 0; i < parameterDeclarations_.Parameter.size(); i++)
    {
        if (PARAMETER_PREFIX + parameterDeclarations_.Parameter[i].name == name ||  // parameter names should not include prefix
            parameterDeclarations_.Parameter[i].name == name)                       // But support also parameter name including prefix
        {
            return &parameterDeclarations_.Parameter[i];
        }
    }

    return 0;
}

int Parameters::GetNumberOfParameters()
{
    return static_cast<int>(parameterDeclarations_.Parameter.size());
}

const char* Parameters::GetParameterName(int index, OSCParameterDeclarations::ParameterType* type)
{
    if (index < 0 || static_cast<unsigned int>(index) >= parameterDeclarations_.Parameter.size())
    {
        LOG_ERROR_AND_QUIT("index {} out of range [0:{}]", index, parameterDeclarations_.Parameter.size() - 1);
        return 0;
    }

    *type = parameterDeclarations_.Parameter[static_cast<unsigned int>(index)].type;

    return parameterDeclarations_.Parameter[static_cast<unsigned int>(index)].name.c_str();
}

int Parameters::setParameterValueByString(std::string name, std::string value)
{
    OSCParameterDeclarations::ParameterStruct* ps = getParameterEntry(name);

    if (!ps)
    {
        return -1;
    }

    if (SetParameterFromString(*ps, value) != 0)
    {
        return -1;
    }

    ps->dirty = true;
    return 0;
}

std::string Parameters::ResolveParametersInString(std::string str)
{
    size_t found;
    while ((found = str.find("$")) != std::string::npos)
    {
        size_t found_space = str.find_first_of(" ({)}-+*/%^!|&<>=,", found);
        if (found_space != std::string::npos)
        {
            str.replace(found, found_space - found, getParameter(str.substr(found, found_space - found)));
        }
        else
        {
            str.replace(found, std::string::npos, getParameter(str.substr(found)));
        }
    }

    return str;
}

static void ReplaceStringInPlace(std::string& subject, const std::string& search, const std::string& replace)
{
    size_t pos = 0;
    while ((pos = subject.find(search, pos)) != std::string::npos)
    {
        subject.replace(pos, search.length(), replace);
        pos += replace.length();
    }
}

// std::string ReadAttributeFrom

std::string Parameters::ReadAttribute(pugi::xml_node node, std::string attribute_name, bool required)
{
    std::string return_value;

    if (!strcmp(attribute_name.c_str(), ""))
    {
        if (required)
        {
            LOG_ERROR_AND_QUIT("Warning: Request to read empty attribute name in XML node {}", node.name());
        }
        return return_value;
    }

    pugi::xml_attribute attr;

    if ((attr = node.attribute(attribute_name.c_str())))
    {
        if (attr.value()[0] == '$' && strlen(attr.value()) > 1)
        {
            if (attr.value()[1] == '{' && strlen(attr.value()) > 2)
            {
                // Resolve expression
                std::string expr  = attr.value();
                std::size_t found = expr.find('}', 2);
                if (found != std::string::npos)
                {
                    expr = expr.substr(2, found - 2);        // trim to bare expression, exclude '{' and '}'
                    expr = ResolveParametersInString(expr);  // replace parameters by their values

                    // Convert from OpenSCENARIO 1.1 operator names to expr op names
                    ReplaceStringInPlace(expr, "not ", "!");
                    ReplaceStringInPlace(expr, "not(", "!(");
                    ReplaceStringInPlace(expr, "and ", "&& ");
                    ReplaceStringInPlace(expr, "or ", "|| ");
                    ReplaceStringInPlace(expr, "true ", "1 ");
                    ReplaceStringInPlace(expr, "false ", "0 ");

                    ExprReturnStruct rs = eval_expr(expr.c_str());
                    if (rs.type == EXPR_RETURN_UNDEFINED && isnan(rs._double))
                    {
                        LOG_ERROR_AND_QUIT("Failed to evaluate the expression : {}\n", attr.value());
                    }

                    if (rs.type == EXPR_RETURN_DOUBLE)
                    {
                        LOG_INFO("Expr {} = {} = {:.10f}", attr.value(), expr, rs._double);
                        if (SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC_RESOLVED))
                        {
                            attr.set_value(rs._double);
                        }
                        return_value = std::to_string(rs._double);
                    }
                    else if (rs.type == EXPR_RETURN_STRING)
                    {
                        LOG_INFO("Expr {} = {} = {}", attr.value(), expr, rs._string.string);
                        if (SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC_RESOLVED))
                        {
                            attr.set_value(rs._string.string);
                        }
                        return_value = rs._string.string;
                    }
                    clear_expr_result(&rs);
                }
                else
                {
                    LOG_ERROR_AND_QUIT("Expression syntax error: {}, missing end '}'", attr.value());
                }
            }
            else
            {
                // Resolve variable
                return_value = getParameter(attr.value());
                if (SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC_RESOLVED))
                {
                    attr.set_value(return_value.c_str());
                }
            }
        }
        else
        {
            return_value = attr.value();
        }
    }
    else
    {
        if (required)
        {
            LOG_ERROR_AND_QUIT("Error: missing required attribute: {} -> {}", node.name(), attribute_name.c_str());
        }
    }

    return return_value;
}

// Find the value closest to current satisfying all constraints in a group (AND). Returns false if the group can't be satisfied.
bool Parameters::NearestInGroup(const ConstraintGroup& group, double current, bool is_integer, double min_allowed, double& result)
{
    // Think of the valid values as a stretch of a number line: [lo ... hi]
    // Every constraint in the group can only shrink that stretch, never grow it
    double lo      = min_allowed;                              // left end of the stretch, 0 if unsigned, else -infinity
    double hi      = std::numeric_limits<double>::infinity();  // right end of the stretch
    bool   lo_open = false;                                    // true if lo itself is NOT allowed (came from ">")
    bool   hi_open = false;                                    // true if hi itself is NOT allowed (came from "<")

    std::vector<double> excluded;  // "holes" in the stretch, values from notEqualTo
    for (const auto& [rule, str] : group)
    {
        const double v = strtod(str);  // the number written in this constraint
        switch (rule)
        {
            case Rule::GREATER_THAN:
            case Rule::GREATER_OR_EQUAL:
            {
                // "x > 3" or "x >= 3": move the left end rightwards, but only if this is stricter than what we have
                // Same number counts as stricter if it is ">" (excludes the number) and we had ">=" (allowed it)
                const bool open = rule == Rule::GREATER_THAN;
                if (v > lo || (v == lo && open))
                {
                    lo      = v;
                    lo_open = open;
                }
                break;
            }
            case Rule::LESS_THAN:
            case Rule::LESS_OR_EQUAL:
            {
                // "x < 3" or "x <= 3": move the right end leftwards, only if stricter than what we have
                const bool open = rule == Rule::LESS_THAN;
                if (v < hi || (v == hi && open))
                {
                    hi      = v;
                    hi_open = open;
                }
                break;
            }
            case Rule::EQUAL_TO:
                // "x == 3": squeeze both ends onto 3, same as ">= 3" and "<= 3" together
                if (v > lo || (v == lo && lo_open))
                {
                    lo      = v;
                    lo_open = false;
                }
                if (v < hi || (v == hi && hi_open))
                {
                    hi      = v;
                    hi_open = false;
                }
                break;
            case Rule::NOT_EQUAL_TO:
                excluded.push_back(v);
                break;
            default:
                break;
        }
    }

    // Convert bounds to the lowest/highest valid value
    if (is_integer)
    {
        lo = lo_open ? std::floor(lo) + 1.0 : std::ceil(lo);
        hi = hi_open ? std::ceil(hi) - 1.0 : std::floor(hi);
    }
    else
    {
        lo += lo_open ? SNAP_OPEN_BOUND_STEP : 0.0;
        hi -= hi_open ? SNAP_OPEN_BOUND_STEP : 0.0;
    }

    if (lo > hi)
    {
        return false;
    }

    const double step     = is_integer ? 1.0 : SNAP_OPEN_BOUND_STEP;
    auto         is_valid = [&](double v) { return v >= lo && v <= hi && std::find(excluded.begin(), excluded.end(), v) == excluded.end(); };

    // Search outwards from the clamped value, lowest first when equally far
    const double start = std::clamp(current, lo, hi);
    for (int n = 0; n <= static_cast<int>(excluded.size()) * 2 + 1; n++)
    {
        for (double candidate : {start - n * step, start + n * step})
        {
            if (is_valid(candidate))
            {
                result = candidate;
                return true;
            }
        }
    }
    return false;
}

// Snap a numeric parameter to the closest valid value among all constraint groups (OR). Ties are resolved towards the lowest value.
bool Parameters::SnapNumeric(const std::vector<ConstraintGroup>& groups, double current, bool is_integer, double min_allowed, double& result)
{
    bool found = false;
    for (const auto& group : groups)
    {
        double candidate = 0.0;
        if (!NearestInGroup(group, current, is_integer, min_allowed, candidate))
        {
            continue;
        }

        // Prefer the closest candidate, on a tie (within tolerance) the lowest
        const double distance_diff = std::fabs(candidate - current) - std::fabs(result - current);
        if (!found || distance_diff < -SMALL_NUMBER || (distance_diff <= SMALL_NUMBER && candidate < result))
        {
            result = candidate;
            found  = true;
        }
    }
    return found;
}

// Pick randomly among the values allowed by the satisfiable groups. Groups requiring several different values are excluded.
bool Parameters::SnapDiscrete(const std::vector<ConstraintGroup>& groups, bool is_bool, std::string& result)
{
    std::vector<std::string> candidates;
    for (const auto& group : groups)
    {
        std::string required = "";
        bool        valid    = true;
        for (const auto& [rule, str] : group)
        {
            // Check if we have more than 1 constraint that is equalTo and they are contradicting eachother
            // If they are contradicting, its not a valid group, because a group has to be valid in order to snap to a value
            if (rule == Rule::EQUAL_TO)
            {
                if (!required.empty() && required != str)
                {
                    valid = false;
                    break;
                }
                required = str;
            }
        }

        // A bool has only two values, so notEqualTo one of them implies the other
        if (is_bool && valid && required.empty())
        {
            for (const auto& [rule, str] : group)
            {
                if (rule == Rule::NOT_EQUAL_TO)
                {
                    required = (str == "true") ? "false" : "true";
                    break;
                }
            }
        }

        // Loop over all groups and see if the chosen string is notEqualTo somewhere
        if (valid && !required.empty())
        {
            for (const auto& [rule, str] : group)
            {
                if (rule == Rule::NOT_EQUAL_TO && str == required)
                {
                    valid = false;
                }
            }
        }

        // Its a valid candidate and not already in the candidates vector, we add it
        if (valid && !required.empty() && std::find(candidates.begin(), candidates.end(), required) == candidates.end())
        {
            candidates.push_back(required);
        }
    }

    // No valid candidates, exit
    if (candidates.empty())
    {
        return false;
    }

    // Randomly pick a name from the valid candidates vector
    result = candidates[static_cast<size_t>(SE_Env::Inst().GetRand().GetNumberBetween(0, static_cast<int>(candidates.size()) - 1))];
    return true;
}

void Parameters::validateValueConstraints(pugi::xml_node declarationsNode)
{
    using Type = OSCParameterDeclarations::ParameterType;
    for (pugi::xml_node declaration = declarationsNode.first_child(); declaration; declaration = declaration.next_sibling())
    {
        const auto first_group = declaration.child("ConstraintGroup");
        if (!first_group)
        {
            continue;
        }

        const std::string      name      = declaration.attribute("name").value();
        const ParameterStruct* parameter = getParameterEntry(name);
        if (!parameter)
        {
            LOG_ERROR_AND_QUIT("Parameter {} not found when validating constraints", name);
        }

        const Type                   type      = parameter->type;
        bool                         any_group = false;
        std::vector<ConstraintGroup> groups;
        for (pugi::xml_node group = first_group; group; group = group.next_sibling("ConstraintGroup"))
        {
            bool            group_result = true;
            ConstraintGroup group_constraints;
            pugi::xml_node  constraint = group.child("ValueConstraint");
            if (!constraint)
            {
                LOG_ERROR_AND_QUIT("Empty constraint group for parameter {}", name);
            }

            for (; constraint; constraint = constraint.next_sibling("ValueConstraint"))
            {
                const std::string rule_text = ReadAttribute(constraint, "rule", true);
                const std::string value     = ReadAttribute(constraint, "value", true);
                const Rule        rule      = ParseRule(rule_text);
                if (rule == Rule::UNDEFINED_RULE)
                {
                    LOG_ERROR_AND_QUIT("Invalid constraint rule '{}' for parameter {}", rule_text, name);
                }

                if ((type == Type::PARAM_TYPE_STRING || type == Type::PARAM_TYPE_BOOL) && rule != Rule::EQUAL_TO && rule != Rule::NOT_EQUAL_TO)
                {
                    LOG_ERROR_AND_QUIT("Constraint rule '{}' is not allowed for parameter {} of this type", rule_text, name);
                }

                group_constraints.emplace_back(rule, value);
                const bool result = EvaluateParameterRule(*parameter, value, rule);
                // Parameters in group evaluated with AND condition
                group_result = group_result && result;
            }
            // If many groups they are evaluated with OR condition, if any group is true we continue the simulation
            any_group = any_group || group_result;
            groups.push_back(std::move(group_constraints));
        }
        if (any_group)
        {
            continue;
        }

        const std::string constraint_mode = SE_Env::Inst().GetOptions().GetOptionValueByEnum(esmini_options::CONFIG_ENUM::VALUE_CONSTRAINT_MODE);
        if (constraint_mode == "error")
        {
            throw ConstraintViolation(
                fmt::format("Value constraint violated for parameter {} (value '{}') (see '--value_constraint_mode' for options)",
                            name,
                            parameter->str_value));
        }
        else if (constraint_mode == "warn")
        {
            LOG_WARN("Value constraint violated for parameter {} (value '{}'), continuing anyway", name, parameter->str_value);
        }
        else if (constraint_mode == "snap")
        {
            const std::string old_value = parameter->str_value;
            std::string       snapped;
            bool              ok = false;

            if (type == Type::PARAM_TYPE_INTEGER || type == Type::PARAM_TYPE_DOUBLE || type == Type::PARAM_TYPE_UNSIGNED_INT ||
                type == Type::PARAM_TYPE_UNSIGNED_SHORT)
            {
                const bool   is_integer  = type != Type::PARAM_TYPE_DOUBLE;
                const double current     = strtod(parameter->str_value);
                double       result      = 0.0;
                const bool   is_unsigned = type == Type::PARAM_TYPE_UNSIGNED_INT || type == Type::PARAM_TYPE_UNSIGNED_SHORT;
                const double min_allowed = is_unsigned ? 0.0 : -std::numeric_limits<double>::infinity();
                if (SnapNumeric(groups, current, is_integer, min_allowed, result))
                {
                    snapped = is_integer ? std::to_string(static_cast<long long>(result)) : fmt::format("{}", result);
                    ok      = true;
                }
            }
            else if (type == Type::PARAM_TYPE_DATETIME)
            {
                // Snap in whole UTC seconds, 1 s being the step to get inside an open bound, then restore the timezone of the original value
                int64_t                      current_seconds = 0;
                std::vector<ConstraintGroup> seconds_groups;
                ok = ParseDateTimeToUTC(parameter->str_value, current_seconds);
                for (const auto& group : groups)
                {
                    ConstraintGroup seconds_group;
                    for (const auto& [rule, str] : group)
                    {
                        int64_t seconds = 0;
                        ok              = ok && ParseDateTimeToUTC(str, seconds);
                        seconds_group.emplace_back(rule, std::to_string(seconds));
                    }
                    seconds_groups.push_back(std::move(seconds_group));
                }

                double result = 0.0;
                if (ok && SnapNumeric(seconds_groups, static_cast<double>(current_seconds), true, -std::numeric_limits<double>::infinity(), result))
                {
                    snapped = FormatDateTimeFromUTC(static_cast<int64_t>(result), parameter->str_value);
                }
                else
                {
                    ok = false;
                }
            }
            else  // STRING, BOOL
            {
                ok = SnapDiscrete(groups, type == Type::PARAM_TYPE_BOOL, snapped);
            }

            if (!ok || setParameterValueByString(name, snapped) != 0)
            {
                throw ConstraintViolation(fmt::format("Failed to snap parameter {} (value '{}') to a valid value", name, old_value));
            }
            LOG_WARN("Value constraint violated for parameter {}, snapped value '{}' -> '{}'", name, old_value, snapped);
        }
        else
        {
            LOG_ERROR_AND_QUIT("Invalid value constraint mode {}, quitting", constraint_mode);
        }
    }
}

void Parameters::parseParameterDeclarations(pugi::xml_node declarationsNode, OSCParameterDeclarations* pd)
{
    bool is_variable = false;
    if (!strcmp(declarationsNode.name(), "VariableDeclarations"))
    {
        is_variable = true;
    }

    for (pugi::xml_node pdChild = declarationsNode.first_child(); pdChild; pdChild = pdChild.next_sibling())
    {
        OSCParameterDeclarations::ParameterStruct param;

        param.name     = pdChild.attribute("name").value();
        param.variable = is_variable;
        param.type     = OSCParameterDeclarations::ParameterType::PARAM_TYPE_STRING;

        // Check for catalog parameter assignements, overriding default value
        // Start from end of parameter list, in case of duplicates we want the most recent
        param.str_value = ReadAttribute(pdChild, "value");
        for (int i = static_cast<int>(catalog_param_assignments.size()) - 1; i >= 0; i--)
        {
            if (param.name == catalog_param_assignments[static_cast<unsigned int>(i)].name)
            {
                param.str_value = catalog_param_assignments[static_cast<unsigned int>(i)].str_value;
                break;
            }
        }

        std::string type_str;
        if (pdChild.attribute("parameterType"))
        {
            type_str = pdChild.attribute("parameterType").value();
        }
        else if (pdChild.attribute("variableType"))
        {
            type_str = pdChild.attribute("variableType").value();
        }
        else
        {
            LOG_ERROR_AND_QUIT("Missing parameter or variable type (or wrongly spelled attribute) for {}", param.name);
        }

        if (type_str == "integer" || type_str == "int")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_INTEGER;
        }
        else if (type_str == "double")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE;
        }
        else if (type_str == "boolean" || type_str == "bool")
        {
            if (type_str == "bool")
            {
                LOG_WARN("INFO: bool type should renamed into boolean - accepting bool this time.");
            }

            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_BOOL;
        }
        else if (type_str == "string")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_STRING;
        }
        else if (type_str == "unsignedInt")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_INT;
        }
        else if (type_str == "unsignedShort")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_SHORT;
        }
        else if (type_str == "dateTime")
        {
            param.type = OSCParameterDeclarations::ParameterType::PARAM_TYPE_DATETIME;
        }
        else
        {
            LOG_ERROR_AND_QUIT("Unexpected Type: {}", type_str);
        }

        if (SetParameterFromString(param, param.str_value) != 0)
        {
            LOG_ERROR_AND_QUIT("Invalid value for parameter {}: {}", param.name, param.str_value);
        }

        auto pos = std::find_if(pd->Parameter.begin(), pd->Parameter.end(), [&param](const auto& p) { return p.name == param.name; });
        if (pos != pd->Parameter.end())
        {
            if (pos->dirty)
            {
                LOG_WARN("Parameter value {} updated from {} to {}", pos->name, param.str_value, pos->str_value);
                continue;
            }
            else
            {
                LOG_WARN("Parameter {} redefined. Previous value {} will be shadowed by {}", pos->name, pos->str_value, param.str_value);
            }
        }

        pd->Parameter.insert(pd->Parameter.begin(), param);
    }
}

void Parameters::Clear()
{
    parameterDeclarations_.Parameter.clear();
    while (!paramDeclarationsSize_.empty())
    {
        paramDeclarationsSize_.pop();
    }
    catalog_param_assignments.clear();
}

void Parameters::Print(std::string typestr)
{
    LOG_INFO("{} {}{}", parameterDeclarations_.Parameter.size(), typestr, parameterDeclarations_.Parameter.size() > 0 ? ":" : "");

    for (size_t i = 0; i < parameterDeclarations_.Parameter.size(); i++)
    {
        LOG_INFO("   {} = {}", parameterDeclarations_.Parameter[i].name, parameterDeclarations_.Parameter[i].str_value);
    }
}

// bool Parameters::CheckAttribute(pugi::xml_node node, std::string attribute_name)
// {
// 	bool check = ReadAttribute(node, attribute_name);
// 	return check
// }
