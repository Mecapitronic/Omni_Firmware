#include "Strategy/Action.h"
#include <map>

#if defined(SIMULATOR) && defined(WOKWI)
extern "C" const char embeddedActionsTxt[] asm("_binary_data_actions_txt_start");
extern "C" const char embeddedActionsJson[] asm("_binary_data_Actions_json_start");
extern "C" const char embeddedPrePriseTxt[] asm("_binary_data_PrePrise_txt_start");
extern "C" const char embeddedDeposeTxt[] asm("_binary_data_Depose_txt_start");

static bool _mockspiffs_preload_actions_txt = []() {
    MockSPIFFS.preload("/actions.txt", String(embeddedActionsTxt));
    MockSPIFFS.preload("/Actions.json", String(embeddedActionsJson));
    MockSPIFFS.preload("/PrePrise.txt", String(embeddedPrePriseTxt));
    MockSPIFFS.preload("/Depose.txt", String(embeddedDeposeTxt));
    return true;
}();
#endif


namespace Strategy
{
    Operation GetActionFileFromString(const String &str)
    {
        for (const auto &pair : operations)
        {
            if (pair.second == str)
            {
                return pair.first;
            }
        }
        return Operation::Nothing; // Default value if not found
    }
} // namespace Strategy