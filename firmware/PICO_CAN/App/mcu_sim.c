#include "mcu_sim.h"
#include "TinyFrame.h"
#include "pid_motor_sim.h"
#include <math.h>

enum { SLOTS=32, PREFIX=23, MOTOR_SIZE=8, MIT_SIZE=10,
       PERIOD_MS=50, CONTROL_MS=5, RX_CAPACITY=1024 };
static TinyFrame tf;
static UART_HandleTypeDef *uart;
static uint8_t telemetry[PREFIX+SLOTS*MOTOR_SIZE], rx_byte, ring[RX_CAPACITY];
static uint8_t tx_buffer[512];
static uint16_t tx_size;
static volatile bool tx_busy, rx_fault;
static volatile uint16_t rx_head, rx_tail;
static uint32_t last_send,last_tick,last_control,applied,watched,tx_dropped,control_steps;
static PidMotor motors[SLOTS];
static uint32_t last_alive[SLOTS];
static void reject(PidMotor *m,uint32_t reason) {++m->rejected;m->last_reject=reason;}
static float centered(uint16_t v,float lo,float hi);
static uint16_t u16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0]<<8|p[1]); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)p[0]<<24|(uint32_t)p[1]<<16|(uint32_t)p[2]<<8|p[3]; }
static void put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)(v>>8);p[1]=(uint8_t)v; }
static void put32(uint8_t *p,uint32_t v) { p[0]=(uint8_t)(v>>24);p[1]=(uint8_t)(v>>16);p[2]=(uint8_t)(v>>8);p[3]=(uint8_t)v; }
static float getfloat(const uint8_t *p) { uint32_t bits=u32(p);float v;memcpy(&v,&bits,4);return v; }
static void putfloat(uint8_t *p,float v) { uint32_t bits;memcpy(&bits,&v,4);put32(p,bits); }
static float decode(uint16_t v,float lo,float hi) {return lo+((float)v/65535.0f)*(hi-lo);}
static uint16_t encode(float v,float lo,float hi) {
    if(v<lo)v=lo;
    if(v>hi)v=hi;
    return (uint16_t)(1.0f+(v-lo)/(hi-lo)*65533.0f+0.5f);
}
static float centered(uint16_t v,float lo,float hi)
{
    return (v==32767U||v==32768U)?0:decode(v,lo,hi);
}
static TF_Result accept_mit(TinyFrame *instance,TF_Msg *message)
{
    (void)instance;
    if(message->len<4U)return TF_STAY;
    uint32_t mask=u32(message->data);unsigned count=0;
    for(uint32_t bits=mask;bits;bits&=bits-1U)++count;
    if(message->len!=4U+count*MIT_SIZE)return TF_STAY;
    /* Validate entire batch before applying any target. */
    unsigned offset=4;
    for(unsigned slot=0;slot<SLOTS;++slot) {
        if(!(mask&(UINT32_C(1)<<slot)))continue;
        PidMotor *m=&motors[slot];const uint8_t *p=message->data+offset;
        watched=slot;
        float kp=decode(u16(p),0,500),v=centered(u16(p+6),-13,13),ff=centered(u16(p+8),-14,14);
        if(!m->enabled) {reject(m,1);return TF_STAY;}
        if(m->mode!=SIM_POSITION && m->mode!=SIM_MIT && m->mode!=SIM_SPEED) {reject(m,2);return TF_STAY;}
        if(kp>100.01f) {reject(m,3);return TF_STAY;}
        if((m->mode==SIM_POSITION && (v!=0||ff!=0)) || (m->mode==SIM_SPEED && ff!=0)) {reject(m,2);return TF_STAY;}
        offset+=MIT_SIZE;
    }
    offset=4;
    for(unsigned slot=0;slot<SLOTS;++slot) {
        if(!(mask&(UINT32_C(1)<<slot)))continue;
        PidMotor *m=&motors[slot];const uint8_t *p=message->data+offset;
        m->kp=decode(u16(p),0,500);m->kd=decode(u16(p+2),0,5);
        m->target=decode(u16(p+4),-12.57f,12.57f);
        m->speed_target=centered(u16(p+6),-13,13);m->tau_ff=centered(u16(p+8),-14,14);
        last_alive[slot]=HAL_GetTick();m->last_reject=0;offset+=MIT_SIZE;
    }
    if(mask)++applied;
    return TF_STAY;
}
static TF_Result accept_config(TinyFrame *instance,TF_Msg *message)
{
    (void)instance;
    if(message->len!=20U && message->len!=24U && message->len!=28U)return TF_STAY;
    const uint8_t *p=message->data;uint32_t slot=u32(p);
    if(slot>=SLOTS)return TF_STAY;
    PidMotor *m=&motors[slot];watched=slot;
    float kp=getfloat(p+4),ki=getfloat(p+8),kd=getfloat(p+12),load=getfloat(p+16);
    float acc=message->len>=24U?getfloat(p+20):m->acceleration;
    uint32_t continuous=message->len==28U?u32(p+24):m->speed_continuous;
    if(continuous>1U || (continuous!=m->speed_continuous && m->enabled)) {reject(m,3);return TF_STAY;}
    if(!isfinite(kp)||!isfinite(ki)||!isfinite(kd)||!isfinite(load)||!isfinite(acc)||
       kp<0||kp>100||ki<0||ki>20||kd<0||kd>5||load< -1||load>1||acc<0.1f||acc>5) {
        reject(m,3);return TF_STAY;
    }
    if(continuous!=m->speed_continuous) {
        m->speed_continuous=continuous;m->position=0;m->at_limit=0;PidMotor_ResetCommand(m);
    }
    m->kp=kp;m->ki=ki;m->kd=kd;m->load=load;m->acceleration=acc;
    m->integral=0;m->last_reject=0;++applied;
    return TF_STAY;
}
static TF_Result accept_control(TinyFrame *instance,TF_Msg *message)
{
    (void)instance;
    /* TYPE 0x32: uint32 slot, action (disable/enable/mode/heartbeat), mode. */
    if(message->len!=12U)return TF_STAY;
    uint32_t slot=u32(message->data),action=u32(message->data+4),mode=u32(message->data+8);
    if(slot>=SLOTS)return TF_STAY;
    PidMotor *m=&motors[slot];
    if(action==3U) {if(m->enabled)last_alive[slot]=HAL_GetTick();return TF_STAY;}
    watched=slot;
    if(action==0U) {m->enabled=0;PidMotor_ResetCommand(m);}
    else if(action==1U) {PidMotor_ResetCommand(m);m->fault=0;m->enabled=1;last_alive[slot]=HAL_GetTick();}
    else if(action==2U && mode<=SIM_SPEED) {
        if(mode!=SIM_SPEED && (m->position>12.57f || m->position< -12.57f)) {
            if(m->enabled) {reject(m,3);return TF_STAY;}
            m->position=0;m->at_limit=0;
        }
        m->mode=mode;PidMotor_ResetCommand(m);
    }
    else {reject(m,3);return TF_STAY;}
    m->last_reject=0;++applied;
    return TF_STAY;
}
void McuSim_Init(UART_HandleTypeDef *handle)
{
    const uint8_t prefix[PREFIX]={0xFF,0xFF,0xFF,0xFF,0x9E,0xA3,0x0A,0x3E,0x3D,0,0,
        0xA3,0x7A,0xE1,80,0x3D,0,0,0,0,0,0,0xDE};
    memcpy(telemetry,prefix,sizeof(prefix));
    for(unsigned i=0;i<SLOTS;++i) {PidMotor_Init(&motors[i]);last_alive[i]=HAL_GetTick();}
    uart=handle;rx_head=rx_tail=0;tx_busy=false;rx_fault=false;
    applied=watched=tx_dropped=control_steps=0;
    TF_InitStatic(&tf,TF_MASTER);TF_AddTypeListener(&tf,0x02,accept_mit);TF_AddTypeListener(&tf,0x31,accept_config);TF_AddTypeListener(&tf,0x32,accept_control);
    last_control=last_tick=HAL_GetTick();last_send=last_tick-PERIOD_MS;
    HAL_NVIC_SetPriority(LPUART1_IRQn,1,0);HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    rx_fault=HAL_UART_Receive_IT(uart,&rx_byte,1)!=HAL_OK;
}
void McuSim_Step(void)
{
    if(rx_fault) {
        HAL_NVIC_DisableIRQ(LPUART1_IRQn);rx_tail=rx_head;
        (void)HAL_UART_AbortReceive(uart);__HAL_UART_SEND_REQ(uart,UART_RXDATA_FLUSH_REQUEST);
        rx_fault=HAL_UART_Receive_IT(uart,&rx_byte,1)!=HAL_OK;
        HAL_NVIC_EnableIRQ(LPUART1_IRQn);TF_ResetParser(&tf);
    }
    uint32_t now=HAL_GetTick();
    for(unsigned i=0;i<SLOTS;++i) {
        if(motors[i].enabled && now-last_alive[i]>1000U) {
            motors[i].enabled=0;motors[i].fault=1;PidMotor_ResetCommand(&motors[i]);
        }
    }
    while(now-last_tick>=10U) {last_tick+=10U;TF_Tick(&tf);}
    while(rx_tail!=rx_head) {uint8_t byte=ring[rx_tail];rx_tail=(uint16_t)((rx_tail+1U)%RX_CAPACITY);TF_AcceptChar(&tf,byte);}
    /* Bound catch-up after a debugger pause; normal 5ms steps are independent of telemetry. */
    if(now-last_control>200U)last_control=now-200U;
    while(now-last_control>=CONTROL_MS) {
        for(unsigned i=0;i<SLOTS;++i)PidMotor_Step(&motors[i],0.005f);
        last_control+=CONTROL_MS;++control_steps;
    }
    if(now-last_send<PERIOD_MS)return;
    last_send=now;
    if(tx_busy) {++tx_dropped;return;}
    tx_size=0;
    for(unsigned slot=0;slot<SLOTS;++slot) {
        unsigned offset=PREFIX+slot*MOTOR_SIZE;PidMotor *m=&motors[slot];
        /* Standard bounded-angle field; detailed PID3 position retains cumulative travel. */
        float angle=(m->mode==SIM_SPEED && m->speed_continuous)?remainderf(m->position,6.283185307f):m->position;
        put16(telemetry+offset,encode(angle,-12.57f,12.57f));
        put16(telemetry+offset+2,encode(m->velocity,-35,35));
        put16(telemetry+offset+4,encode(m->effort,-50,50));
        telemetry[offset+6]=61;telemetry[offset+7]=m->enabled?2:0;
    }
    (void)TF_SendSimple(&tf,0x01,telemetry,sizeof(telemetry));
    /* TYPE 0x30, PID3: board timestamp/applied command count/slot + 15 float values + counters. */
    uint8_t state[128];memcpy(state,"PID3",4);put32(state+4,now);put32(state+8,applied);put32(state+12,watched);
    PidMotor *m=&motors[watched];
    const float values[15]={m->target,m->position,m->velocity,m->effort,m->error,m->integral,
        m->kp,m->ki,m->kd,m->load,m->p_term,m->i_term,m->d_term,0.08f,0.12f};
    for(unsigned i=0;i<15;++i)putfloat(state+16+i*4,values[i]);
    put32(state+76,control_steps);put32(state+80,tx_dropped);
    put32(state+84,m->mode);put32(state+88,m->enabled);put32(state+92,m->fault);
    put32(state+96,m->rejected);putfloat(state+100,m->speed_target);
    putfloat(state+104,m->speed_reference);putfloat(state+108,m->tau_ff);
    putfloat(state+112,m->acceleration);put32(state+116,m->last_reject);
    put32(state+120,m->speed_continuous);put32(state+124,m->at_limit);
    (void)TF_SendSimple(&tf,0x30,state,sizeof(state));
    tx_busy=true;
    if(HAL_UART_Transmit_IT(uart,tx_buffer,tx_size)!=HAL_OK) {tx_busy=false;++tx_dropped;}
}
void TF_WriteImpl(TinyFrame *instance,const uint8_t *buffer,uint32_t size)
{
    (void)instance;
    if(tx_size+size<=sizeof(tx_buffer)) {memcpy(tx_buffer+tx_size,buffer,size);tx_size+=(uint16_t)size;}
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle) {if(handle==uart)tx_busy=false;}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle)
{
    if(handle!=uart)return;
    uint16_t next=(uint16_t)((rx_head+1U)%RX_CAPACITY);
    if(next==rx_tail)rx_fault=true;else {ring[rx_head]=rx_byte;rx_head=next;}
    if(HAL_UART_Receive_IT(uart,&rx_byte,1)!=HAL_OK)rx_fault=true;
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle) {if(handle==uart)rx_fault=true;}
