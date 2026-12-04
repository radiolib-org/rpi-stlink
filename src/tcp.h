/*
 * rpi-stlink — TCP front end speaking the stlink-server protocol.
 *
 * This lets OpenOCD drive the emulator with `st-link backend tcp` over
 * 127.0.0.1:7184 (the OpenOCD default stlink-server port) — no USB stack
 * involved. Only the command subset OpenOCD's stlink driver uses is
 * implemented (protocol API v2):
 *
 *   0x06 GET_SERVER_VERSION  -> 16B [api, major, minor, build] (no status)
 *   0x00 REFRESH_DEVICE_LIST -> 4B status
 *   0x01 GET_NB_DEV          -> 4B device count (no status)
 *   0x02 GET_DEV_INFO        -> 8B req / 45B reply
 *   0x03 OPEN_DEV            -> 8B req / 8B reply
 *   0x05 SEND_USB_CMD        -> 32B header [+data] / 4B status [+data]
 *   0x04 CLOSE_DEV           -> 4B status
 *
 * All fields little-endian; TCP status 0x00000001 = OK.
 */
#ifndef RPI_STLINK_TCP_H
#define RPI_STLINK_TCP_H

/* Run the TCP server (blocks). port is the listen port (7184 default).
 * Returns 0 after the client disconnects and the server exits cleanly. */
int tcp_server_run(int port);

#endif /* RPI_STLINK_TCP_H */
