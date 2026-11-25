#ifndef ACTION_H
#define ACTION_H

#include "ESP32_Helper.h"
#include "Structure.h"
#include <unordered_map>
#include <vector>

namespace Strategy
{
    enum class Operation
    {
        Nothing,
        PrePrise,
        Prise,
        PreDepose,
        Depose
    };

    const std::unordered_map<Operation, String, ESP32_Helper::EnumTypeHash<Operation>> operations = {
        {Operation::Nothing, ""},
        {Operation::PrePrise, "PrePrise"},
        {Operation::Prise, "Prise"},
        {Operation::PreDepose, "PreDepose"},
        {Operation::Depose, "Depose"}};
    
    Operation GetActionFileFromString(const String &str);

    struct Action : public IJsonSerializable
    {
        uint16_t ID = 0;
        String desc;
        t_vertexID vertexID = 0;
        float orientation = 0.0f;
        bool available = false;
        bool done = false;
        uint8_t iteration = 0;
        Operation pre = Operation::Nothing;
        Operation post = Operation::Nothing;
        uint8_t allow = 0;
        uint8_t deny = 0;

        bool FromJson(const JsonDocument &document) override
        {
            return FromJson(document.as<JsonObjectConst>());
        }

        bool FromJson(JsonObjectConst object)
        {
            if (!object["ID"].is<uint16_t>())
            {
                Printer::printError("Invalid action JSON: expected ID as uint16_t");
                return false;
            }
            if (!object["desc"].is<String>())
            {
                Printer::printError("Invalid action JSON: expected desc as String");
                return false;
            }
            if (!object["vertexID"].is<uint8_t>())
            {
                Printer::printError("Invalid action JSON: expected vertexID as uint8_t");
                return false;
            }
            if (!object["available"].is<bool>())
            {
                Printer::printError("Invalid action JSON: expected available as bool");
                return false;
            }
            if (!object["done"].is<bool>())
            {
                Printer::printError("Invalid action JSON: expected done as bool");
                return false;
            }
            if (!object["iteration"].is<uint8_t>())
            {
                Printer::printError("Invalid action JSON: expected iteration as uint8_t");
                return false;
            }
            if (!object["pre"].is<String>())
            {
                Printer::printError("Invalid action JSON: expected pre as String");
                return false;
            }
            if (!object["post"].is<String>())
            {
                Printer::printError("Invalid action JSON: expected post as String");
                return false;
            }
            if (!object["allow"].is<uint8_t>())
            {
                Printer::printError("Invalid action JSON: expected allow as uint8_t");
                return false;
            }
            if (!object["deny"].is<uint8_t>())
            {
                Printer::printError("Invalid action JSON: expected deny as uint8_t");
                return false;
            }

            ID = object["ID"].as<uint16_t>();
            desc = object["desc"].as<String>();
            vertexID = static_cast<t_vertexID>(object["vertexID"].as<uint8_t>());
            available = object["available"].as<bool>();
            done = object["done"].as<bool>();
            iteration = object["iteration"].as<uint8_t>();
            pre = GetActionFileFromString(object["pre"].as<String>());
            post = GetActionFileFromString(object["post"].as<String>());
            allow = object["allow"].as<uint8_t>();
            deny = object["deny"].as<uint8_t>();

            return true;
        }

        void ToJson(JsonDocument &document) const override
        {
            ToJson(document.to<JsonObject>());
        }

        void ToJson(JsonObject object) const
        {
            object["ID"] = ID;
            object["desc"] = desc;
            object["vertexID"] = (uint8_t)vertexID;
            object["available"] = available;
            object["done"] = done;
            object["iteration"] = iteration;
            object["pre"] = operations.at(pre);
            object["post"] = operations.at(post);
            object["allow"] = allow;
            object["deny"] = deny;
        }

        void Print() const
        {
            Printer::println(
                "Action ID = %u, desc = %s, vertexID = %u, available = %s, done = %s, iteration = "
                "%u, pre = %s, post = %s, allow = %u, deny = %u",
                static_cast<unsigned>(ID),
                desc.c_str(),
                static_cast<unsigned>(vertexID),
                available ? "true" : "false",
                done ? "true" : "false",
                static_cast<unsigned>(iteration),
                operations.at(pre).c_str(),
                operations.at(post).c_str(),
                static_cast<unsigned>(allow),
                static_cast<unsigned>(deny));
        }
    };

    struct ActionList : public IJsonSerializable
    {
        String date;
        std::vector<Action> actions;

        bool FromJson(const JsonDocument &document) override
        {
            if (!document["date"].is<String>())
            {
                Printer::printError("Invalid action list JSON: expected date as String");
                return false;
            }
            if (!document["actions"].is<JsonArrayConst>())
            {
                Printer::printError("Invalid action list JSON: expected actions as Array");
                return false;
            }

            std::vector<Action> loadedActions;
            for (JsonObjectConst object : document["actions"].as<JsonArrayConst>())
            {
                Action action;
                if (!action.FromJson(object))
                    continue; // Skip invalid action
                loadedActions.push_back(action);
            }
            date = document["date"].as<String>();
            actions.swap(loadedActions);
            return true;
        }

        void ToJson(JsonDocument &document) const override
        {
            document.to<JsonObject>();
            document["date"] = date;
            JsonArray array = document["actions"].to<JsonArray>();
            for (const Action &action : actions)
                action.ToJson(array.add<JsonObject>());
        }
    
        void Print() const
        {
            Printer::println("Action List Date: %s", date.c_str());
            for (const Action &action : actions)
                action.Print();
        }
    };
}
#endif
