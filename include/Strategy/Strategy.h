#ifndef STRATEGY_H
#define STRATEGY_H

#include "Action.h"
#include "ESP32_Helper.h"
#include <unordered_map>
#include <vector>
#include "Trajectory.h"

namespace Strategy
{
    void Initialisation();
    void ReadActionListFile(String fileName);
    std::vector<Command> ReadOperationFile(String fileName);

    bool ExecuteAction(uint8_t ID);
    int16_t GetNextAvailableActionID();
    int16_t GetClosestAvailableActionID(const PoseF &robotPose);

    void PrintStrategy();
    void PrintOperationCommands();
}

#endif // STRATEGY_H