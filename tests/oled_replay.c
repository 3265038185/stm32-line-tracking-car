/* 桌面模拟 I2C。核对实际绘制结果、每次传输上限和掉线处理。 */
#include <assert.h>  /* 引入assert.h中的接口与类型。 */
#include "../User/oled.c"  /* 引入../User/oled.c中的接口与类型。 */

static uint8_t panel[4][128], page, column, control, index_in_frame;  /* 跨调用保留panel[4][128]、页号、column、控制、index_in_frame。 */
static unsigned calls, bytes, failed;  /* 跨调用保留calls、字节数、failed。 */

void I2C_GenerateSTART(I2C_TypeDef *port, FunctionalState on)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    assert(port==OLED_I2C && on==ENABLE);  /* 校验模拟结果，不满足条件时报告失败。 */
    index_in_frame=0;  /* 清零或复位index_in_frame。 */
    calls++;  /* calls加一。 */
}
void I2C_GenerateSTOP(I2C_TypeDef *port, FunctionalState on)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    assert(port==OLED_I2C && on==ENABLE);  /* 校验模拟结果，不满足条件时报告失败。 */
}
void I2C_Send7bitAddress(I2C_TypeDef *port, uint8_t address, uint8_t direction)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    assert(port==OLED_I2C && address==OLED_I2C_ADDR && direction==I2C_Direction_Transmitter);  /* 校验模拟结果，不满足条件时报告失败。 */
}
ErrorStatus I2C_CheckEvent(I2C_TypeDef *port, uint32_t event)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    (void)port; (void)event;  /* 显式忽略该值，保留同一调用接口。 */
    return failed ? ERROR : SUCCESS;  /* 返回按条件选择两个候选值之一。 */
}
void I2C_SendData(I2C_TypeDef *port, uint8_t v)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    (void)port;  /* 显式忽略该值，保留同一调用接口。 */
    bytes++;  /* 字节数加一。 */
    if (!index_in_frame++) control=v;  /* 检查括号内判据的反向结果，设置控制，取值为v。 */
    else if (control==0x40) {  /* 前面分支未命中，控制等于0x40时。 */
        assert(page<4 && column<128);  /* 校验模拟结果，不满足条件时报告失败。 */
        panel[page][column++]=v;  /* panel[page][column加一。 */
    } else if ((v&0xf0)==0xb0) page=v&15;  /* 前面分支未命中，按位检查指定信号，依据结果决定是否执行，计算并保存页号。 */
    else if ((v&0xf0)==0x10) column=(column&15)|((v&15)<<4);  /* 前面分支未命中，按位检查指定信号，依据结果决定是否执行，左移到对应位再参与计算，写入column。 */
    else column=(column&0xf0)|(v&15);  /* 前面分支未命中，计算并保存column。 */
}
static void flush_screen(void)  /* 接口用途：调用 flush_screen。 */
{
    unsigned n;  /* 声明n。 */
    for(n=0;n<100;n++) {  /* 按初值、继续条件和步进依次处理各项。 */
        calls=bytes=0;  /* 计算并保存calls。 */
        oled_service();  /* 在控制间隙刷新最多两个字符。 */
        assert(calls<=2 && bytes<=17);  /* 校验模拟结果，不满足条件时报告失败。 */
        if(!calls) break;  /* calls为零时，退出本层循环或选择结构。 */
    }
    assert(n<100 && !memcmp(visible,desired,sizeof(visible)));  /* 校验模拟结果，不满足条件时报告失败。 */
    for(n=0;n<4*21;n++) {  /* 按初值、继续条件和步进依次处理各项。 */
        unsigned row=n/21, col=n%21;  /* 设置行号，取值为取余，使索引或计数按周期回绕。 */
        assert(!memcmp(panel[row]+6*col,FONT5X7[font_index(visible[row][col])],5));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!panel[row][6*col+5]);  /* 校验模拟结果，不满足条件时报告失败。 */
    }
}
int main(void)  /* 接口用途：运行固件主循环。 */
{
    memset(visible,' ',sizeof(visible));  /* 逐字节填充指定内存。 */
    s_oled_ready=1;  /* 将s_oled_ready置为1。 */
    oled_clear();  /* 清除待显示的文字。 */
    oled_show_distance(120,5,-120,31,4,9,31,1,105);  /* 更新显示 oled_show_distance。 */
    assert(!calls);  /* 校验模拟结果，不满足条件时报告失败。 */
    oled_service();  /* 在控制间隙刷新最多两个字符。 */
    assert(calls==2 && bytes<=17);  /* 校验模拟结果，不满足条件时报告失败。 */
    oled_show_status("crossing 2","END RUN");  /* 提交两行状态文字。 */
    oled_show_ring("END WAIT  ");  /* 提交当前路线阶段。 */
    flush_screen();  /* 调用 flush_screen。 */
    assert(!memcmp(visible[0],"crossing 2 ",11));  /* 校验模拟结果，不满足条件时报告失败。 */
    assert(!memcmp(visible[2],"END WAIT ",9));  /* 校验模拟结果，不满足条件时报告失败。 */
    oled_show_tuning(-32768,-32768,32767);  /* 更新显示 oled_show_tuning。 */
    flush_screen();  /* 调用 flush_screen。 */
    oled_show_avoid_fault("NO ENC",6,10,2,99,1,-105,105);  /* 更新显示 oled_show_avoid_fault。 */
    flush_screen();  /* 调用 flush_screen。 */
    assert(!memcmp(visible[0],"V3 S6 NO ENC ",13));  /* 校验模拟结果，不满足条件时报告失败。 */
    /* 不能只核对显存文字。字体表中缺少字符时会在真屏上留空。 */
    assert(font_index('Q')!=font_index(' ') && font_index('F')!=font_index(' '));
    assert(!memcmp(visible[1],"Q10 F2 ",7) && !memcmp(visible[3],"UART ERR ",9));
    oled_show_avoid_fault("NO ENC",2,0,0,0,0,0,0);
    flush_screen(); assert(!memcmp(visible[3],"NO POLL ",8));
    oled_show_avoid_fault("NO ENC",2,39,0,0,0,0,0);
    flush_screen(); assert(!memcmp(visible[3],"NO DATA ",8));
    oled_show_avoid_fault("NO ENC",2,39,0,55,0,0,0);
    flush_screen(); assert(!memcmp(visible[3],"NO TOTAL ",9));
    oled_show_avoid_fault("NO ENC",2,39,3,209,0,0,0);
    flush_screen(); assert(!memcmp(visible[3],"DATA LOST ",10));
    oled_show_status("STOP","END");  /* 提交两行状态文字。 */
    flush_screen();  /* 调用 flush_screen。 */
    assert(!memcmp(visible[0],"STOP ",5) && visible[2][0]==' ');  /* 校验模拟结果，不满足条件时报告失败。 */
    oled_show_result(58070u, 9315u, 320u);  /* 检查个位百分秒的补零和毫米单位。 */
    flush_screen();
    assert(!memcmp(visible[0],"STOP END ",9) && !memcmp(visible[1],"TOTAL=9.315m ",13));
    assert(!memcmp(visible[2],"T=58.07s ",9) && !memcmp(visible[3],"G=320 ",6));
    /* 真屏依赖字模，不能只检查字符串。 */
    { const char *it="TOTAL=9.315m"; while (*it) assert(font_index(*it++)!=font_index(' ')); }
    oled_show_result(150000u, 0u, 0u);
    flush_screen();
    assert(!memcmp(visible[2],"T=150.00s ",10) && !memcmp(visible[3],"G=0 ",4));
    assert(!memcmp(visible[1],"TOTAL=0.000m ",13));
    oled_show_result(0xffffffffu, 0xfffffffeu, 65535u);
    flush_screen();
    assert(!memcmp(visible[1],"TOTAL=4294967.294m ",19) && !memcmp(visible[3],"G=65535 ",8));
    oled_show_result(150000u, 10005u, 320u);
    flush_screen();
    assert(!memcmp(visible[1],"TOTAL=10.005m   ",16)); /* 更新短字符串应清除旧尾部。 */
    oled_show_result(0u, ODOM_TRIP_UNKNOWN, 0u);
    flush_screen();
    assert(!memcmp(visible[1],"TOTAL=--.---m ",14));
    failed=1;  /* 将failed置为1。 */
    oled_show_ring("R7 SEEK");  /* 提交当前路线阶段。 */
    oled_service();  /* 在控制间隙刷新最多两个字符。 */
    assert(!s_oled_ready);  /* 校验模拟结果，不满足条件时报告失败。 */
    calls=0;  /* 清零或复位calls。 */
    oled_service();  /* 在控制间隙刷新最多两个字符。 */
    assert(calls==0);  /* 校验模拟结果，不满足条件时报告失败。 */
    return 0;  /* 返回0。 */
}
