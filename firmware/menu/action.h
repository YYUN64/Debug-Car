#ifndef ACTION_H
#define ACTION_H

/* ============================================================
 *  action.h  ——  只有"声明"，没有真正执行的代码
 *
 *  为什么要这个文件？
 *    C 编译器是从上往下一行行读的。menu.c 里要调用 do_action()，
 *    就必须在调用之前先"见过"这个名字，否则报
 *        implicit declaration of function 'do_action'
 *    所以在 .h 里提前写一句"这个函数存在、参数是什么"，
 *    menu.c 只要 #include "action.h" 就算见过了。
 *
 *  打个比方：
 *      action.h = 餐厅的菜单（只有菜名和价格）
 *      action.c = 后厨（真正做菜的地方）
 * ============================================================ */

/* 开机时调一次：记下开机时刻，用来算"运行时间" */
void action_init(void);

/* 菜单里按 3 执行命令时调：
 *     scr  = 第几屏（menu.c 里的 screen）
 *     item = 这一屏的第几项（menu.c 里的 cursor[screen]） */
void do_action(int oled, int arrow);

void tick(int ms); // 计时

/* 每次画屏时调一次：打印一行"灯和电机现在什么状态"。
 * 这个纯粹是方便你自己验收，用不上可以整段删掉。 */
void show_status(void);

/* ---- 第 2 项 LED 控制（2026-11-29 加）----
 * 赛题要求：LED 控制子菜单里直接按 1 / 2 / 4，
 *   1 = 两灯常灭 ↔ 常亮；2 = 两灯交替；4 = 返回主菜单（且两灯常灭）。
 * 这三个函数只改 action.c 里的状态，真正驱动 LED 的那一步由
 * 平台层负责（板端在 main.c 里按 led_state() 调 led1_set/led2_set）。 */
int  led_state(int i);      /* 第 i 个灯现在亮不亮：1 亮 / 0 灭 */
void led_toggle_all(void);  /* 两灯常亮 ↔ 常灭（会停掉交替） */
void led_all_off(void);     /* 两灯都灭，并停掉交替 */
void led_alt_start(void);   /* 开始交替：一个亮一个灭，之后每 500ms 翻 */

#endif /* ACTION_H */
