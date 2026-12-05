#include "menu.h"
#include "oled.h"
#include "key.h"
#include "DRV8870.h"

#define MENU_TASK_MIN      1
#define MENU_TASK_MAX      4
#define MENU_PAGE_ITEMS    4

int Key_Count = 0;
int Task_Num = 0;
int i = MENU_TASK_MIN;
char OLED_FLAG = 1;

extern int key1, key2, key3, key4;
extern int task;

typedef struct
{
    uint8_t id;
    char *name;
} MenuTask_t;

static const MenuTask_t MenuTaskList[MENU_TASK_MAX] =
{
    {1, "Task1"},
    {2, "Task2"},
    {3, "Task3"},
    {4, "Task4"}
};

void Key1_Scan(void)
{
}

static void Menu_ReadKey(void)
{
    key1 = Key1_IsPressed();
    key2 = Key2_IsPressed();
    key3 = Key3_IsPressed();
    key4 = Key4_IsPressed();
}

static void Menu_ResetToSelect(void)
{
    OLED_FLAG = 1;
    i = MENU_TASK_MIN;
    task = 0;
    Task_Num = 0;
    Motor_Set(0, 0);
}

static void Menu_SelectNext(void)
{
    i++;
    if (i > MENU_TASK_MAX)
    {
        i = MENU_TASK_MIN;
    }
}

static void Menu_StartTask(void)
{
    task = MenuTaskList[i - MENU_TASK_MIN].id;
    Task_Num = task;
    OLED_FLAG = 2;
}

static void Menu_HandleKey(void)
{
    if (key4)
    {
        Menu_ResetToSelect();
        return;
    }

    if (OLED_FLAG != 1)
    {
        return;
    }

    if (key1)
    {
        Menu_SelectNext();
    }
    else if (key2)
    {
        Menu_StartTask();
    }
}

static void OLED_DrawMenuCursor(uint8_t select)
{
    uint8_t row;

    for (row = 0; row < MENU_PAGE_ITEMS; row++)
    {
        OLED_ShowString((uint8_t)(row + 1), 1, MenuTaskList[row].name);
    }

    if ((select >= MENU_TASK_MIN) && (select <= MENU_TASK_MAX))
    {
        OLED_ShowString((uint8_t)select, 7, "<-");
    }
}

static void OLED_DrawTaskRun(void)
{
    OLED_ShowString(1, 1, "Task_Run:");
    OLED_ShowNum(1, 10, (uint32_t)task, 1);
    OLED_ShowString(4, 1, "K4:Back");
}

void OLED_Show_Task(void)
{
    static int last_i = 0;
    static char last_flag = 0;
    static int last_task = -1;

    Menu_ReadKey();
    Menu_HandleKey();

    if (OLED_FLAG == 1)
    {
        if ((last_flag != OLED_FLAG) || (last_i != i))
        {
            OLED_Clear();
            OLED_DrawMenuCursor((uint8_t)i);
            last_i = i;
            last_flag = OLED_FLAG;
            last_task = task;
        }
    }
    else
    {
        if ((last_flag != OLED_FLAG) || (last_task != task))
        {
            OLED_Clear();
            OLED_DrawTaskRun();
            last_flag = OLED_FLAG;
            last_task = task;
            last_i = i;
        }
    }
}
