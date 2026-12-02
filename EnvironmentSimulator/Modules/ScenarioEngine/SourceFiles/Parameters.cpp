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
#include "ScenarioReader.hpp"
#include "simple_expr.h"
#include "logger.hpp"
#include <cstdint>

using namespace scenarioengine;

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
