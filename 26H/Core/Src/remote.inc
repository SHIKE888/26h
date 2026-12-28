/* USART2: foreground commands only. The IRQ only assembles bounded lines. */
static Console console;
static uint8_t rx2;
static char reply[224];
#define LOG_LEN 41
#define LOG_SLOTS 32
#define LOG_HIST 2048
static uint8_t log_on;
static uint8_t log_ring[LOG_SLOTS][LOG_LEN];
static uint8_t log_hist[LOG_HIST][LOG_LEN];
static uint8_t log_hist_gen[LOG_HIST];
static volatile uint16_t log_head, log_tail, log_seq;
static uint8_t log_session;
static const char *state_name[]={"IDLE","RUN","HOLD","ESTOP","CAL","ZERO","SAMPLE"};

/* Advance DMA from TxCplt (interrupt context) or the 100 Hz snapshot. */
static void log_start_next(void)
{
    if(!log_on || log_tail==log_head || huart2.gState!=HAL_UART_STATE_READY) return;
    uint16_t idx=log_tail;
    if(HAL_UART_Transmit_DMA(&huart2,log_ring[idx],LOG_LEN)==HAL_OK)
        log_tail=(uint16_t)((idx+1)%LOG_SLOTS);
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart==&huart2 && log_on) log_start_next();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if(h!=&huart2) return;
    console_byte(&console,h->ErrorCode ? 256 : rx2,HAL_GetTick());
    HAL_UART_Receive_IT(h,&rx2,1);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if(h!=&huart2) return;
    console_byte(&console,256,HAL_GetTick());
    if(h->RxState==HAL_UART_STATE_READY) HAL_UART_Receive_IT(h,&rx2,1);
}

static void respond(const char *msg)
{
    int n=snprintf(reply,sizeof reply,"%s\r\n",msg);
    if(n>0 && n<(int)sizeof reply){
        if(huart2.gState!=HAL_UART_STATE_READY) HAL_UART_AbortTransmit(&huart2);
        HAL_UART_Transmit(&huart2,(uint8_t*)reply,n,30);
    }
}
static void status_reply(void)
{
    char msg[210];
    K230TrackData f=K230_Snapshot();
    snprintf(msg,sizeof msg,"OK F%d %s READY=%u FAULT=%u FAIL=%u MS=%lu MM=%ld X=%u AGE=%lu ANG=%ld MASK=%u A=%ld B=%ld",
        g_mode+1,state_name[g_state],ready_ticks>=16,BallBalance_DemoFault(),late,
        (unsigned long)g_run_ticks*10,(long)travel_mm,f.x,(unsigned long)(HAL_GetTick()-f.stamp),
        (long)(100*BallBalance_GetAngle()),g_trace_status,(long)g_speed_snapshot_a,(long)g_speed_snapshot_b);
    respond(msg);
}
static int stationary(void)
{
    return !g_target_speed_a && !g_target_speed_b && !g_speed_snapshot_a && !g_speed_snapshot_b;
}
/* 100 Hz binary frame, one snapshot per TIM1 control cycle. Layout:
 * A5 5A | seq u16 | flags u8 | fault u8 | ms u16 | mm u16(0.1mm) |
 * fwd i16 | yaw i16(mrad) | curve u8 | x i16(0.1mm) | v i16(0.1mm/s) |
 * tgt i16(0.1mm) | ang i16(0.01deg) | feed i16(0.001deg) | rawx u16 |
 * age u8 | mask u8 | ta,tb,sa,sb i16 | turn i16(0.1count) |
 * crc16 @ bytes 2..38. All little-endian. Tuning comes from GET. */
static inline void log_put16(uint8_t *p,int16_t v)
{
    p[0]=(uint8_t)(uint16_t)v;
    p[1]=(uint8_t)((uint16_t)v>>8);
}
static inline int16_t log_i16(float v)
{
    if(v>32767.f) return 32767;
    if(v<-32768.f) return -32768;
    return (int16_t)(v+(v>=0 ? .5f : -.5f));
}
static inline uint16_t log_u16(float v)
{
    if(v<=0.f) return 0;
    if(v>=65535.f) return 65535;
    return (uint16_t)(v+.5f);
}
static inline uint16_t log_crc16(const uint8_t *p,unsigned n)
{
    uint16_t c=0xFFFF;
    while(n--){
        c^=(uint16_t)(*p++)<<8;
        for(unsigned i=0;i<8;i++)
            c=(c&0x8000)?(uint16_t)((c<<1)^0x1021):(uint16_t)(c<<1);
    }
    return c;
}
static void log_capture(void)
{
    uint16_t seq=++log_seq;
    uint16_t next=(uint16_t)((log_head+1)%LOG_SLOTS);
    if(!log_on || next==log_tail) return;
    BallBalanceTrace b;
    BallBalance_Trace(&b);
    K230TrackData f=K230_Snapshot();
    uint32_t now=HAL_GetTick();
    uint8_t *p=log_ring[log_head];
    p[0]=0xA5;p[1]=0x5A;
    log_put16(p+2,(int16_t)seq);
    p[4]=(uint8_t)((g_state&7)|((g_mode&7)<<3)|(ready_ticks>=16?0x40:0)|(late?0x80:0));
    p[5]=BallBalance_DemoFault();
    uint16_t run_ms=(uint16_t)(g_run_ticks>6553u?65535u:g_run_ticks*10u);
    p[6]=(uint8_t)run_ms;p[7]=(uint8_t)(run_ms>>8);
    log_put16(p+8,(int16_t)log_u16(travel_mm*10.f));
    log_put16(p+10,log_i16(entry.forward*10.f));
    log_put16(p+12,log_i16(entry.yaw*1000.f));
    p[14]=entry.curve;
    log_put16(p+15,log_i16(b.x_mm*10.f));
    log_put16(p+17,log_i16(b.v_mm*10.f));
    log_put16(p+19,log_i16(b.target_mm*10.f));
    log_put16(p+21,log_i16(b.angle*100.f));
    log_put16(p+23,log_i16(b.feed*1000.f));
    log_put16(p+25,(int16_t)f.x);
    uint32_t age=now-f.stamp;
    p[27]=(uint8_t)(age>255u?255u:age);
    p[28]=g_trace_status;
    log_put16(p+29,log_i16((float)g_target_speed_a));
    log_put16(p+31,log_i16((float)g_target_speed_b));
    log_put16(p+33,log_i16((float)g_speed_snapshot_a));
    log_put16(p+35,log_i16((float)g_speed_snapshot_b));
    log_put16(p+37,log_i16(g_track.line.turn*10.f));
    log_put16(p+39,(int16_t)log_crc16(p+2,37));
    uint16_t h=(uint16_t)((seq-1u)%LOG_HIST);
    memcpy(log_hist[h],p,LOG_LEN);
    log_hist_gen[h]=log_session;
    log_head=next;
    log_start_next();
}
/* Return 1 only for an accepted short-key request, acknowledged after dispatch. */
static int remote_poll(uint8_t *key,uint8_t *left,uint8_t *right)
{
    char cmd[48],msg[100];
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    strcpy(cmd,console.pending);
    console.pending[0]=0;
    uint32_t age=HAL_GetTick()-console.received;
    __set_PRIMASK(irq);
    if(!*cmd) return 0;
    if(!strcmp(cmd,"STOP")){
        *key=*left=*right=0;
        if(g_state==STATE_CALIBRATION || g_state==STATE_ZERO_SET){
            respond("ERR LOCAL");return 0;
        }
        __disable_irq();
        g_state=STATE_ESTOP;
        Track_Stop();
        Motor_EmergencyBrake(500);
        BallBalance_Pause();
        g_custom_sampling=ready_ticks=0;
        park_request=1;
        __set_PRIMASK(irq);
        respond("OK STOP");return 0;
    }
    if(age>300){respond("ERR STALE");return 0;}
    if(!strcmp(cmd,"STATUS")){status_reply();return 0;}
    if(!strcmp(cmd,"PING")){respond("OK PONG");return 0;}
    if(!strncmp(cmd,"TILT ",5)){
        if(g_state!=STATE_IDLE || g_mode!=MODE_TRACK_PURE || !stationary()){respond("ERR BUSY");return 0;}
        const char *p=cmd+5;
        int sign=1,cdeg=0;
        if(*p=='-'){sign=-1;++p;} else if(*p=='+') ++p;
        if(*p<'0' || *p>'9'){respond("ERR PARAM");return 0;}
        while(*p>='0' && *p<='9' && cdeg<10000) cdeg=cdeg*10+(*p++-'0');
        if(*p){respond("ERR PARAM");return 0;}
        cdeg*=sign;
        if(cdeg< -4500 || cdeg>2993){respond("ERR RANGE");return 0;}
        BallBalance_Pause();
        if(!StepMotor_EnsureEnabled(&g_step_motor)){respond("ERR MOTOR");return 0;}
        StepMotor_SetSpeed(&g_step_motor,10);
        StepMotor_SetAcc(&g_step_motor,0);
        if(!StepMotor_SetAngle(&g_step_motor,cdeg*.01f)){respond("ERR STEP");return 0;}
        snprintf(msg,sizeof msg,"OK TILT=%d",cdeg);
        respond(msg);return 0;
    }
    if(!strcmp(cmd,"SHAFT")){
        if(g_state!=STATE_IDLE || g_mode!=MODE_TRACK_PURE || !stationary() || !BallBalance_IsPaused()){
            respond("ERR BUSY");return 0;
        }
        float a=StepMotor_ReadPosition(&g_step_motor);
        int cdeg=(int)(a*100.f+(a>=0?0.5f:-0.5f));
        snprintf(msg,sizeof msg,"OK SHAFT=%d",cdeg);
        respond(msg);return 0;
    }
    if(!strcmp(cmd,"LOG ON")){
        if(++log_session==0) log_session=1;
        log_head=log_tail=log_seq=0;
        log_on=1;
        respond("OK LOG ON");return 0;
    }
    if(!strcmp(cmd,"LOG OFF")){
        log_on=0;
        log_head=log_tail=0;
        respond("OK LOG OFF");return 0;
    }
    if(!strncmp(cmd,"LOG GET ",8)){
        const char *s=cmd+8;
        unsigned n=0;
        while(*s>='0'&&*s<='9'&&n<65535u) n=n*10u+(unsigned)(*s++-'0');
        if(*s||n<1u||n>65535u){respond("ERR PARAM");return 0;}
        uint16_t h=(uint16_t)((n-1u)%LOG_HIST);
        uint8_t *f=log_hist[h];
        uint16_t got=(uint16_t)f[2]|((uint16_t)f[3]<<8);
        if(log_hist_gen[h]==log_session && n<=log_seq && got==(uint16_t)n){
            if(huart2.gState!=HAL_UART_STATE_READY) HAL_UART_AbortTransmit(&huart2);
            HAL_UART_Transmit(&huart2,f,LOG_LEN,30);
        } else respond("ERR RANGE");
        return 0;
    }
    if(*key || *left || *right){respond("ERR KEY");return 0;}
    if(!strcmp(cmd,"GET") || !strcmp(cmd,"DEFAULT") || !strncmp(cmd,"SET ",4)){
        if(strcmp(cmd,"GET")){
            if((g_state!=STATE_IDLE && g_state!=STATE_HOLD) || !stationary()){
                respond("ERR BUSY");return 0;
            }
            if(!strcmp(cmd,"DEFAULT")) tuning=TUNE_DEFAULT;
            else if(!tune_set(&tuning,cmd+4)){respond("ERR PARAM");return 0;}
        }
        snprintf(msg,sizeof msg,"OK KP=%d KV=%d FF=%d SLEW=%d BIAS=%d",
            tuning.kp,tuning.kv,tuning.ff,tuning.slew,tuning.bias);
        respond(msg);return 0;
    }
    /* Continue the completed F3 segment using the normal F1 docking logic.
     * No pending action and no host writes to live odometry. */
    if(!strcmp(cmd,"RETURN F3")){
        uint8_t m=g_trace_status;
        if(g_state!=STATE_HOLD || g_mode!=MODE_DUAL_8S ||
           !return_ready(straight_end,travel_mm) ||
           BallBalance_DemoFault() || !stationary() || Motor_BrakeUpdate() ||
           !m || m==255 || bar_seen(m)){
            respond("ERR RETURN");return 0;
        }
        float prior=travel_mm;
        select_mode(MODE_TRACK_PURE);
        Track_Start(TRACK_BASE_SPEED_DEFAULT);
        Motor_SpeedControl_Init();
        g_run_limit=2000;
        begin_run_from(prior);
        status_reply();return 0;
    }
    if(!strcmp(cmd,"ACK")){
        if((g_state!=STATE_HOLD && g_state!=STATE_ESTOP) || !stationary() || Motor_BrakeUpdate()){
            respond("ERR BUSY");return 0;
        }
        *key=KEY_EVENT_SHORT;return 1;
    }
    int mode=!strncmp(cmd,"MODE F",6),start=!strncmp(cmd,"START F",7);
    if(!mode && !start){respond("ERR CMD");return 0;}
    unsigned i=mode?6:7;
    if(cmd[i]<'1'||cmd[i]>'5'||cmd[i+1]){respond("ERR MODE");return 0;}
    FuncMode requested=(FuncMode)(cmd[i]-'1');
    if(g_state!=STATE_IDLE || !stationary() || Motor_BrakeUpdate()){
        respond("ERR BUSY");return 0;
    }
    if(mode){
        select_mode(requested);
        respond(requested==MODE_DUAL_8S && BallBalance_IsPaused()?"ERR PREP":"OK MODE");
        return 0;
    }
    if(requested!=g_mode){respond("ERR MODE");return 0;}
    if(g_mode==MODE_DUAL_8S && (ready_ticks<16 || !f3_ready())){
        respond("ERR NOT_READY");return 0;
    }
    if(g_mode!=MODE_TRACK_PURE && !Calibration_IsValid()){respond("ERR CAL");return 0;}
    if(g_mode!=MODE_BALL_DEMO && (!g_trace_status || g_trace_status==255)){
        respond("ERR LINE");return 0;
    }
    *key=KEY_EVENT_SHORT;return 1;
}
