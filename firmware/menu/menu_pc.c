#include <stdio.h>
#include "menu.h"
#include "action.h"
#include "follow.h"

void menu_render(void)                 /* 原来 draw() 里那三行，原样搬过来 */
{
    int i;
    printf("\n=== %s ===\n", title[screen]);
    for (i = 0; i < LINE; i++) {
        if (lines[i][0] != '\0') printf("%s\n", lines[i]);
    }
    show_status();
}

int main(void)
{
    int key;
    menu_init();
    menu_draw();
    while (scanf("%d", &key) == 1) {
        menu_key(key);
        if (menu_dirty()) menu_draw();  /* 和板子主循环同一个形态 */
    }
    return 0;
}

/* ---- 循迹在 PC 上不做真事，只给个提示（板端实现在 hw/src/follow.c）---- */
void follow_start(void) { printf("  >> [PC] 循迹开始\n"); }
void follow_stop(void)  { printf("  >> [PC] 循迹停止\n"); }
int  follow_running(void) { return 0; }
void follow_tick(int ms) { (void)ms; }
int  follow_finished(void) { return 0; }
int  follow_lap_ms(void) { return 0; }
int  follow_left_pwm(void) { return 0; }
int  follow_right_pwm(void) { return 0; }
int  follow_mask(void) { return 0; }
