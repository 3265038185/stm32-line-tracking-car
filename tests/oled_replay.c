/* 桌面模拟 I2C。核对实际绘制结果、每次传输上限和掉线处理。 */
#include <assert.h>
#include "../User/oled.c"

static uint8_t panel[4][128], page, column, control, index_in_frame;
static unsigned calls, bytes, failed;

void I2C_GenerateSTART(I2C_TypeDef *port, FunctionalState on)
{
    assert(port==OLED_I2C && on==ENABLE);
    index_in_frame=0;
    calls++;
}
void I2C_GenerateSTOP(I2C_TypeDef *port, FunctionalState on)
{
    assert(port==OLED_I2C && on==ENABLE);
}
void I2C_Send7bitAddress(I2C_TypeDef *port, uint8_t address, uint8_t direction)
{
    assert(port==OLED_I2C && address==OLED_I2C_ADDR && direction==I2C_Direction_Transmitter);
}
ErrorStatus I2C_CheckEvent(I2C_TypeDef *port, uint32_t event)
{
    (void)port; (void)event;
    return failed ? ERROR : SUCCESS;
}
void I2C_SendData(I2C_TypeDef *port, uint8_t v)
{
    (void)port;
    bytes++;
    if (!index_in_frame++) control=v;
    else if (control==0x40) {
        assert(page<4 && column<128);
        panel[page][column++]=v;
    } else if ((v&0xf0)==0xb0) page=v&15;
    else if ((v&0xf0)==0x10) column=(column&15)|((v&15)<<4);
    else column=(column&0xf0)|(v&15);
}
static void flush_screen(void)
{
    unsigned n;
    for(n=0;n<100;n++) {
        calls=bytes=0;
        oled_service();
        assert(calls<=2 && bytes<=17);
        if(!calls) break;
    }
    assert(n<100 && !memcmp(visible,desired,sizeof(visible)));
    for(n=0;n<4*21;n++) {
        unsigned row=n/21, col=n%21;
        assert(!memcmp(panel[row]+6*col,FONT5X7[font_index(visible[row][col])],5));
        assert(!panel[row][6*col+5]);
    }
}
int main(void)
{
    memset(visible,' ',sizeof(visible));
    s_oled_ready=1;
    oled_clear();
    oled_show_distance(120,5,-120,31,4,9,31,1,105);
    assert(!calls);
    oled_service();
    assert(calls==2 && bytes<=17);
    oled_show_status("crossing 2","END RUN");
    oled_show_ring("END WAIT  ");
    flush_screen();
    assert(!memcmp(visible[0],"crossing 2 ",11));
    assert(!memcmp(visible[2],"END WAIT ",9));
    oled_show_tuning(-32768,-32768,32767);
    flush_screen();
    oled_show_avoid_fault("NO ENC",6,10,2,99,1,-105,105);
    flush_screen();
    assert(!memcmp(visible[0],"V3 S6 NO ENC ",13));
    oled_show_status("STOP","END");
    flush_screen();
    assert(!memcmp(visible[0],"STOP ",5) && visible[2][0]==' ');
    failed=1;
    oled_show_ring("R7 SEEK");
    oled_service();
    assert(!s_oled_ready);
    calls=0;
    oled_service();
    assert(calls==0);
    return 0;
}
