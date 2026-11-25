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
        println("Executing Action ID: %d", ID);
        if (actionList.actions[ID].done)
        {
            println("Action %d already done, skipping execution.", ID);
            return false;
        }
        if(!actionList.actions[ID].available)
        {
            println("Action %d is not available, skipping execution.", ID);
            return false;
        }

        // Pre action operations
        if(!operationCommands[actionList.actions[ID].pre].empty())
        {
            println("Executing Pre-Action Operations for Action ID: %d", ID);
            for (const auto& cmd : operationCommands[actionList.actions[ID].pre])
            {
                ESP32_Helper::HandleCommand(cmd);
            }
        }
        else
        {
            println("No Pre-Action Operations for Action ID: %d", ID);
        }

        // Move to the vertex, there already is a timeout of 10 sec for each move function
        println("Navigating to Vertex ID: %d", actionList.actions[ID].vertexID);
        Trajectory::GoToVertex(actionList.actions[ID].vertexID,0,0);
        if(Trajectory::HasTimedOut())
        {
            println("Action %d: Navigation to vertex %d timed out.", ID, actionList.actions[ID].vertexID);
            actionList.actions[ID].iteration++;
            return false;
        }
        println("Orienting to angle: %0.2f", actionList.actions[ID].orientation);
        Trajectory::RotateToOrientation(actionList.actions[ID].orientation,0,0);
        if(Trajectory::HasTimedOut())
        {
            println("Action %d: Orientation to angle %0.2f timed out.", ID, actionList.actions[ID].orientation);
            actionList.actions[ID].iteration++;
            return false;
        }

        // Post action operations
        if(!operationCommands[actionList.actions[ID].post].empty())
        {
            println("Executing Post-Action Operations for Action ID: %d", ID);
            for (const auto& cmd : operationCommands[actionList.actions[ID].post])
            {
                ESP32_Helper::HandleCommand(cmd);
            }
        }
        else
        {
            println("No Post-Action Operations for Action ID: %d", ID);
        }

        actionList.actions[ID].done = true;
        actionList.actions[ID].available = false;
        println("Action ID: %d executed successfully.", ID);
        return true;
    }

    int16_t GetNextAvailableActionID()
    {
        for (size_t i = 0; i < actionList.actions.size(); i++)
        {
            if (actionList.actions[i].available && !actionList.actions[i].done)
            {
                return i;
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