#ifndef DYNAMIXEL_H
#define DYNAMIXEL_H

#define DXL_UART            (XMC_UART0_CH1)
#define ESP_UART            (XMC_UART1_CH0)
#define LEGS_ACTIVE 6

extern float present_velocity[LEGS_ACTIVE + 1];
extern float present_position[LEGS_ACTIVE + 1];
extern float present_current[LEGS_ACTIVE + 1];
extern float goal_velocity[LEGS_ACTIVE + 1];

extern Buehler buehler_clocks[LEGS_ACTIVE + 1];
extern int8_t cur_gait;
extern volatile bool autonomous;

// uint32_t Sys_Millis(void);
void setup_dynamixel(void);
uint8_t sync_read_current(void);
uint8_t sync_read_state(void);
void sync_write_velocity(void);
void dynamixel_send_packet(uint8_t *packet, uint16_t length);
void initialize_gait();
void update_gait();
int8_t get_user_command(void);
unsigned short update_crc(unsigned short crc_accum, unsigned char *data_blk_ptr, unsigned short data_blk_size);
void adapt_gait(float accumulated_current);

#endif /* DYNAMIXEL_H */