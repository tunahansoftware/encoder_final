#include "encoder_can_lib.h"
#include "string.h"

static CAN_HandleTypeDef *encoder_hcan;
static int32_t encoder_position = 0;
static int32_t encoder_velocity = 0;
static uint8_t encoder_node_id = ENCODER_NODE_ID;

#define SDO_CLIENT_TO_SERVER 0x600
#define SDO_SERVER_TO_CLIENT 0x580
#define SDO_WRITE_4BYTE      0x23
#define SDO_READ_REQ         0x40

void Encoder_CAN_Init(CAN_HandleTypeDef *hcan, uint8_t node_id)
{
    encoder_hcan = hcan;
    encoder_node_id = node_id;
}

static void Encoder_Send_Write(uint16_t index, uint8_t subindex, uint32_t data)
{
    CAN_TxHeaderTypeDef txHeader;
    uint8_t txData[8];
    uint32_t txMailbox;

    txHeader.StdId = SDO_CLIENT_TO_SERVER + encoder_node_id;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = 8;

    txData[0] = SDO_WRITE_4BYTE;
    txData[1] = index & 0xFF;
    txData[2] = (index >> 8) & 0xFF;
    txData[3] = subindex;
    txData[4] = data & 0xFF;
    txData[5] = (data >> 8) & 0xFF;
    txData[6] = (data >> 16) & 0xFF;
    txData[7] = (data >> 24) & 0xFF;

    HAL_CAN_AddTxMessage(encoder_hcan, &txHeader, txData, &txMailbox);
}

void Encoder_Send_Read(uint16_t index, uint8_t subIndex)
{
    CAN_TxHeaderTypeDef txHeader;
    uint8_t txData[8] = {0};
    uint32_t txMailbox;

    txHeader.StdId = SDO_CLIENT_TO_SERVER + encoder_node_id;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = 8;

    txData[0] = SDO_READ_REQ;
    txData[1] = index & 0xFF;
    txData[2] = (index >> 8) & 0xFF;
    txData[3] = subIndex;

    HAL_CAN_AddTxMessage(encoder_hcan, &txHeader, txData, &txMailbox);
}

void Encoder_RequestPosition(void)
{
    Encoder_Send_Read(ENCODER_POSITION_INDEX, 0x00);
}

void Encoder_RequestVelocity(void)
{
    Encoder_Send_Read(ENCODER_VELOCITY_INDEX, 0x00);
}

void Encoder_SetPreset(int32_t preset_value)
{
    Encoder_Send_Write(ENCODER_PRESET_INDEX, 0x00, (uint32_t)preset_value);
}

void Encoder_StoreParameters(void)
{
    Encoder_Send_Write(0x1010, 0x01, 0x65766173); // 'save' in ASCII
}

void Encoder_Calibrate(void)
{
    Encoder_SetPreset(0);
    Encoder_StoreParameters();
}

int32_t Encoder_GetPosition(void)
{
    return encoder_position;
}

int32_t Encoder_GetVelocity(void)
{
    return encoder_velocity;
}

float Encoder_AngleDegree(void)
{
    float cpr = 4096.0f;
    float angle = ((float)encoder_position / cpr) * 360.0f;
    angle = fmodf(angle, 360.0f);
    return (angle < 0) ? angle + 360.0f : angle;
}

void Encoder_Send_Status(void)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint8_t data[8];
    uint32_t TxMailbox;

    int32_t pos = encoder_position;
    int32_t vel = encoder_velocity;

    data[0] = pos & 0xFF;
    data[1] = (pos >> 8) & 0xFF;
    data[2] = (pos >> 16) & 0xFF;
    data[3] = (pos >> 24) & 0xFF;
    data[4] = vel & 0xFF;
    data[5] = (vel >> 8) & 0xFF;
    data[6] = (vel >> 16) & 0xFF;
    data[7] = (vel >> 24) & 0xFF;

    TxHeader.StdId = 0x123;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;

    HAL_CAN_AddTxMessage(encoder_hcan, &TxHeader, data, &TxMailbox);
}

void Encoder_ProcessResponse(CAN_RxHeaderTypeDef *rxHeader, uint8_t *rxData)
{
    if (rxHeader->StdId == (SDO_SERVER_TO_CLIENT + encoder_node_id))
    {
        uint16_t index = rxData[1] | (rxData[2] << 8);
        uint8_t subIndex = rxData[3];
        int32_t value = (int32_t)(rxData[4] | (rxData[5] << 8) | (rxData[6] << 16) | (rxData[7] << 24));

        if (index == ENCODER_POSITION_INDEX && subIndex == 0x00)
            encoder_position = value;
        else if (index == ENCODER_VELOCITY_INDEX && subIndex == 0x00)
            encoder_velocity = value;
    }
}

void Encoder_TimeHandler(void)
{
    Encoder_RequestPosition();
    Encoder_RequestVelocity();
}
