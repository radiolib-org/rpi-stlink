/*
 * rpi-stlink — ST-Link V2 command processor.
 *
 * Speaks the ST-Link V2 API (api-v2, firmware V2J28) used by OpenOCD's
 * stlink driver. The command handler is fronted by the TCP server
 * (tcp.c), which speaks OpenOCD's `st-link backend tcp` protocol.
 *
 * Only the "minimal-features" command subset is implemented — everything
 * OpenOCD's dapdirect transport needs:
 *   - raw DP/AP register access (READ/WRITE_DAP_REG)
 *   - AP open/close (INIT_AP/CLOSE_AP)
 *   - version / mode / target voltage / idcode
 *   - debug mode enter/exit, SWD set freq, nRST drive
 * The memory-access commands (0x07..0x0D, 0x47, 0x48, 0x50, 0x51, 0x52, 0x54)
 * are deliberately NOT advertised: with no STLINK_F_HAS_CSW feature bit,
 * OpenOCD drives the mem-AP protocol (CSW/TAR/DRW) itself through
 * READ/WRITE_DAP_REG, which is exactly what this emulator provides.
 *
 * Thread model: one ST-Link session is active at a time; the caller must
 * serialise calls to stlink_exec() (a mutex is held internally).
 */
#ifndef RPI_STLINK_STLINK_H
#define RPI_STLINK_STLINK_H

#include <stdint.h>
#include <stddef.h>

/* Execute one ST-Link V2 command.
 *
 * cmd is the 16-byte command buffer (bytes beyond the command are ignored).
 * resp receives the response; *resp_len is set to the number of valid bytes
 * returned. Returns 0 on success, or a negative value if the command/size is
 * invalid (transport should then answer with a STALL/NAK as appropriate).
 */
int stlink_exec(const uint8_t *cmd, uint8_t *resp, size_t *resp_len);

/* Reset per-session state (mode back to standby). Called when a client
 * connects/disconnects so a fresh session always starts clean. */
void stlink_reset(void);

#endif /* RPI_STLINK_STLINK_H */
