#include "Strategy/Strategy.h"

using namespace Printer;

namespace Strategy
{
    ActionList actionList;

    std::unordered_map<Operation, std::vector<Command>, ESP32_Helper::EnumTypeHash<Operation>> operationCommands;

    void Initialisation()
    {
        println("Initialisation Strategy");
        ReadActionListFile("Actions.json");
        for(const auto& file : operations)
        {
            if(file.first != Operation::Nothing)
            {
                operationCommands[file.first] = ReadOperationFile(file.second + ".txt");
            }
        }
    }

    void ReadActionListFile(String fileName)
    {
        println("Reading ActionList file: %s", fileName.c_str());

        JsonDocument doc;
        if(!JSON_Helper::LoadJsonFile(doc, fileName))
        {
            printError("Failed to load ActionList file: " + fileName);
            return;
        }
        println("ActionList file loaded successfully: %s", fileName.c_str());
        actionList.FromJson(doc);
        for (size_t i = 0; i < actionList.actions.size(); i++)
        {
            println("Action %d:", i);
            actionList.actions[i].Print();
        }
    }

    std::vector<Command> ReadOperationFile(String fileName)
    {
        std::vector<String> lines;
        lines.clear();
        std::vector<Command> commands;
        commands.clear();
        size_t index = 0;
        println("Reading Operation file: %s", fileName.c_str());
        if (FileSystem_Helper::ReadFileByLine(fileName, lines))
        {
            for (size_t i = 0; i < lines.size(); i++)
            {
                // println("Line %d: %s", i, lines[i].c_str());
                if (lines[i].length() == 0)
                    continue;
                // we split with ';' or '\n' as separator
                std::vector<String> substrings;
                substrings.push_back("");
                for (size_t j = 0; j < lines[i].length(); j++)
                {
                    substrings.back() += lines[i][j];
                    if (lines[i][j] == ';')
                    {
                        substrings.push_back("");
                    }
                }
                // Last command of the line
                substrings.back() += ';';

                for (size_t k = 0; k < substrings.size(); k++)
                {
                    // println("Line Substring %d: %s", k, substrings[k].c_str());
                    if (substrings[k].length() > 0)
                    {
                        Command cmd = ESP32_Helper::ParseCommand(substrings[k]);
                        if (ESP32_Helper::IsCommandRegistered(cmd.cmd))
                        {
                            commands.emplace_back();
                            commands.back() = cmd;
                            index++;
                            println(
                                "Operation %d: %s", index, cmd.ToString().c_str());
                        }
                        else
                        {
                            printError("Operation" + cmd.ToString()
                                       + " is not a registered command");
                        }
                    }
                }
            }
        }
        else
        {
            printError("Failed to read Operation file: " + fileName);
        }
        return commands;
    }

    boolean ExecuteAction(uint8_t ID)
    {
        Action *currentAction = nullptr;
        for (Action &action : actionList.actions)
        {
            if(action.ID == ID)
            {
                currentAction = &action;
                break;
            }
        }
        if (currentAction == nullptr)
        {
            println("Action ID %d not found in action list.", ID);
            return false;
        }

        Action &action = *currentAction;

        println("Executing Action ID %d : %s", action.ID, action.desc.c_str());
        if (action.done)
        {
            println("Action %d already done, skipping execution.", ID);
            return false;
        }
        if(!action.available)
        {
            println("Action %d is not available, skipping execution.", ID);
            return false;
        }

        // Pre action operations
        if(!operationCommands[action.pre].empty())
        {
            println("Executing Pre-Action Operations for Action ID: %d", ID);
            for (const auto& cmd : operationCommands[action.pre])
            {
                ESP32_Helper::HandleCommand(cmd);
            }
        }
        else
        {
            println("No Pre-Action Operations for Action ID: %d", ID);
        }

        // Move to the vertex, there already is a timeout of 10 sec for each move function
        println("Going to Vertex ID: %d", action.vertexID);
        Trajectory::GoToVertex(action.vertexID);
        if(Trajectory::HasTimedOut())
        {
            println("Action %d: Going to vertex %d timed out.", action.ID, action.vertexID);
            action.iteration++;
            return false;
        }
        println("Orienting to angle: %0.2f", action.orientation);
        Trajectory::RotateToOrientation(action.orientation);
        if(Trajectory::HasTimedOut())
        {
            println("Action %d: Orientation to angle %0.2f timed out.", action.ID, action.orientation);
            action.iteration++;
            return false;
        }

        // Post action operations
        if(!operationCommands[action.post].empty())
        {
            println("Executing Post-Action Operations for Action ID: %d", ID);
            for (const auto& cmd : operationCommands[action.post])
            {
                ESP32_Helper::HandleCommand(cmd);
            }
        }
        else
        {
            println("No Post-Action Operations for Action ID: %d", ID);
        }

        // Allow/Deny actions
        for (Action &relatedAction : actionList.actions)
        {
            if(relatedAction.ID == action.allow)
            {
                relatedAction.available = true;
                println("Action ID: %d is now available.", relatedAction.ID);
            }    
            if(relatedAction.ID == action.deny)
            {
                relatedAction.available = false;
                println("Action ID: %d is now unavailable.", relatedAction.ID);
            }
        }

        action.done = true;
        action.available = false;
        println("Action ID: %d executed successfully.", ID);
        return true;
    }

    int16_t GetNextAvailableActionID()
    {
        for (Action &action : actionList.actions)
        {
            if (action.available && !action.done)
            {
                return action.ID;
            }
        }
        return -1; // No available action found
    }

    void PrintStrategy()
    {
        println("Strategy ActionList");
        for (auto &&action : actionList.actions)
        {
          action.Print();
        }
    }

    void PrintOperationCommands()
    {
        println("Strategy Operation Commands");
        for (const auto& pair : operationCommands)
        {
            println("Operation: %s", operations.at(pair.first).c_str());
            for (const Command& cmd : pair.second)
            {
                Command cmdCopy = cmd; // Create a copy to avoid modifying the original
                println("  Command: %s", cmdCopy.ToString().c_str());
            }
        }
    }

} // namespace Strategy