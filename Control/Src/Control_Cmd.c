#include "Control_Cmd.h"
#include "Control_State.h"
#include "stdint.h"
#include "string.h"

/* 命令类型 */
enum { CMD_AXIS = 0, CMD_ACTION };

/* 动作编号 */
enum { ACT_RANDOM = 0, ACT_GO, ACT_STOP, ACT_LEVEL };

typedef struct
{
    const char *key;    /* 字符串 */
    uint8_t     kind;   /* CMD_AXIS / CMD_ACTION */
    uint8_t     arg;    /* 轴编号 或 动作编号 */
} CMD_ENTRY;

static const CMD_ENTRY cmd_table[] =
{
    { "X",      CMD_AXIS,   POSE_AXIS_X     },
    { "Y",      CMD_AXIS,   POSE_AXIS_Y     },
    { "Z",      CMD_AXIS,   POSE_AXIS_Z     },
    { "TH",     CMD_AXIS,   POSE_AXIS_THETA },
    { "PH",     CMD_AXIS,   POSE_AXIS_PHI   },
    { "AL",     CMD_AXIS,   POSE_AXIS_ALPHA },
    { "LVL",    CMD_ACTION, ACT_LEVEL       },
    { "RANDOM", CMD_ACTION, ACT_RANDOM      },
    { "GO",     CMD_ACTION, ACT_GO          },
    { "STOP",   CMD_ACTION, ACT_STOP        },
};

void Cmd_Handle(const char *key, float value)
{
    uint8_t i;

    if (key == NULL) return;

    for (i = 0; i < sizeof(cmd_table) / sizeof(cmd_table[0]); i++)
    {
        /* strcmp 返回 0 表示相等；不等于 0 才跳过 */
        if (strcmp(key, cmd_table[i].key) != 0) continue;

        if (cmd_table[i].kind == CMD_AXIS)
        {
            State_Jog((POSE_AXIS)cmd_table[i].arg, value);
        }
        else
        {
            switch (cmd_table[i].arg)
            {
            case ACT_RANDOM: State_Random();                          break;
            case ACT_GO:     State_Go();                              break;
            case ACT_STOP:   State_Stop();                            break;
            case ACT_LEVEL:  State_SetLevel((uint8_t)(value + 0.5f)); break;
            default: break;
            }
        }

        return;
    }
}
