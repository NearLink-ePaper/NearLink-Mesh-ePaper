/** BLE Gateway — BLE+SLE 共存手机桥接模块 */
#ifndef BLE_GATEWAY_H
#define BLE_GATEWAY_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化 BLE Gateway 模块 */
void ble_gateway_init(void);

/** 通过 BLE GATT Notify 向手机发送数据 */
int ble_gateway_send_to_phone(uint16_t src_addr, const uint8_t *data, uint16_t len);

/** 查询手机是否已通过 BLE 连接到 Gateway */
bool ble_gateway_is_connected(void);

/** 查询 Gateway 是否需要重新启动 BLE 广播等待手机重连 */
bool ble_gateway_needs_reconnect(void);

/** 清除重连标志（主循环处理完重连逻辑后调用） */
void ble_gateway_clear_reconnect(void);

/** 接收拓扑响应数据（由 mesh_main.c 在收到 0xFE 帧时调用） */
void ble_gateway_on_topo_resp(const uint8_t *data, uint16_t len);

/** 接收全局重构控制帧（PREPARE_RESP / RESULT） */
void ble_gateway_on_rebuild_ctrl(uint16_t src_addr, const uint8_t *data, uint16_t len);

/** 拓扑收集超时检查（在主循环中周期调用） */
void ble_gateway_topo_tick(void);

/** 图片流控状态机驱动（在主循环中周期调用） */
void ble_gateway_img_tick(void);

/** 查询流控引擎是否处于活跃传输状态 */
bool ble_gateway_fc_is_active(void);

/** 处理图片传输的上行响应消息 */
int ble_gateway_send_image_response(uint16_t src_addr, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* BLE_GATEWAY_H */