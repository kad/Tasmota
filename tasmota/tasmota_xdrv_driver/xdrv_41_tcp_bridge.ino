/*
  xdrv_41_tcp_bridge.ino - TCP to serial bridge

  Copyright (C) 2021  Theo Arends and Stephan Hadinger

  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#ifdef USE_TCP_BRIDGE

#define XDRV_41                    41

#ifndef TCP_BRIDGE_CONNECTIONS
#define TCP_BRIDGE_CONNECTIONS 2    // number of maximum parallel connections
#endif

#ifndef TCP_BRIDGE_BUF_SIZE
#define TCP_BRIDGE_BUF_SIZE    255  // size of the buffer, above 132 required for efficient XMODEM
#endif

//const uint16_t tcp_port = 8880;
WiFiServer   *server_tcp = nullptr;
//WiFiClient   client_tcp1, client_tcp2;
WiFiClient   client_tcp[TCP_BRIDGE_CONNECTIONS];
uint8_t      client_next = 0;
uint8_t     *tcp_buf = nullptr;     // data transfer buffer
bool         ip_filter_enabled = false;
IPAddress    ip_filter;
bool         tcp_serial = false;

#include <TasmotaSerial.h>
TasmotaSerial *TCPSerial = nullptr;

const char kTCPCommands[] PROGMEM = "TCP" "|"    // prefix
  "Start" "|" "Baudrate" "|" "Config" "|" "Connect"
  ;

void (* const TCPCommand[])(void) PROGMEM = {
  &CmndTCPStart, &CmndTCPBaudrate, &CmndTCPConfig, &CmndTCPConnect
  };

#ifdef USE_RFC2217
/*********************************************************************************************\
 * Enable USE_TCP_BRIDGE and USE_RFC2217 and assign TCP Tx/Rx pins.
 * RFC2217Start <port>[,<IPv4 allow>] starts a single-client server; port 0 stops it.
 * TCPStart selects the original raw TCP mode. Only one mode can run at a time.
 * Each session starts at TCPBaudrate (default 115200) and 8N1.
 * TCPBaudrate/TCPConfig are restored on exit.
 * Remote changes are RAM-only; no persistent settings are added.
 * Supports 50..2000000 baud, 5..8 data bits, N/O/E parity and 1/2 stop bits.
 * ESP8266 software serial supports no parity and at most 115200 baud.
 * No UART flow control or physical modem/break signals. DTR/RTS/break settings
 * are acknowledged as virtual states for clients that set these on opening.
 * RX purge discards received bytes. TX purge cannot recall bytes sent to UART.
 * Like raw TCP, this is unauthenticated: use a trusted network and/or IP filter.
\*********************************************************************************************/

const char kRFC2217Commands[] PROGMEM = "RFC2217|Start";
void (* const RFC2217Command[])(void) PROGMEM = { &CmndRFC2217Start };

enum RFC2217Telnet {
  RFC_BINARY = 0, RFC_SUPPRESS_GO_AHEAD = 3, RFC_COM_PORT = 44,
  RFC_SE = 240, RFC_SB = 250, RFC_WILL = 251, RFC_WONT = 252,
  RFC_DO = 253, RFC_DONT = 254, RFC_IAC = 255
};
enum RFC2217Commands {
  RFC_SET_BAUDRATE = 1, RFC_SET_DATASIZE = 2, RFC_SET_PARITY = 3,
  RFC_SET_STOPSIZE = 4, RFC_SET_CONTROL = 5, RFC_NOTIFY_LINESTATE = 6,
  RFC_NOTIFY_MODEMSTATE = 7, RFC_FLOWCONTROL_SUSPEND = 8, RFC_FLOWCONTROL_RESUME = 9,
  RFC_SET_LINESTATE_MASK = 10, RFC_SET_MODEMSTATE_MASK = 11, RFC_PURGE_DATA = 12,
  RFC_SERVER_OFFSET = 100
};
enum RFC2217Control {
  RFC_FLOW_NONE = 1, RFC_FLOW_HARDWARE = 3,
  RFC_BREAK_QUERY = 4, RFC_RTS_OFF = 12,
  RFC_FLOW_QUERY_IN = 13, RFC_FLOW_NONE_IN = 14, RFC_FLOW_DSR_IN = 19
};
enum RFC2217Parity { RFC_PARITY_NONE = 1, RFC_PARITY_ODD = 2, RFC_PARITY_EVEN = 3 };
enum RFC2217Purge {
  RFC_PURGE_RECEIVE = 1, RFC_PURGE_TRANSMIT = 2, RFC_PURGE_BOTH = 3
};
enum RFC2217Parser { RFC_DATA, RFC_COMMAND, RFC_OPTION, RFC_SUB, RFC_SUB_IAC };

struct {
  bool active = false;
  bool suspended = false;
  bool suboption_overflow = false;
  uint8_t parser_state = RFC_DATA;
  uint8_t telnet_command = 0;
  uint8_t suboption_len = 0;
  uint8_t suboption[6];
  uint8_t local_options = 0;
  uint8_t remote_options = 0;
  uint8_t control_state = 0;
  uint32_t baudrate = 115200;
  uint8_t config = 3;  // 8N1
} RFC2217;

bool RFC2217Write(const uint8_t *data, size_t length) {
  WiFiClient &client = client_tcp[0];
  while (length && client.connected()) {
    size_t written = client.write(data, length);
    if (!written) { break; }
    data += written;
    length -= written;
  }
  if (length) { client.stop(); }
  return !length;
}

void RFC2217Reply(uint8_t command, const uint8_t *data, size_t length) {
  uint8_t buffer[14] = { RFC_IAC, RFC_SB, RFC_COM_PORT, uint8_t(command + RFC_SERVER_OFFSET) };
  size_t used = 4;
  for (size_t i = 0; i < length; i++) {
    buffer[used++] = data[i];
    if (RFC_IAC == data[i]) { buffer[used++] = RFC_IAC; }
  }
  buffer[used++] = RFC_IAC;
  buffer[used++] = RFC_SE;
  RFC2217Write(buffer, used);
}

uint32_t RFC2217DefaultBaudrate(void) {
  uint32_t baudrate = Settings->tcp_baudrate ? Settings->tcp_baudrate * 300 : 115200;
#ifdef ESP8266
  if (!TCPSerial->hardwareSerial() && (baudrate > 115200)) { baudrate = 115200; }
#endif
  return baudrate;
}

bool RFC2217Configure(uint32_t baudrate, uint8_t config) {
#ifdef ESP8266
  if (!TCPSerial->hardwareSerial() && ((baudrate > 115200) || (config & 0x18))) { return false; }
#endif
  if ((baudrate == RFC2217.baudrate) && (config == RFC2217.config)) { return true; }
  if (TCPSerial->begin(baudrate, ConvertSerialConfig(config))) {
    RFC2217.baudrate = baudrate;
    RFC2217.config = config;
    return true;
  }
  TCPSerial->begin(RFC2217.baudrate, ConvertSerialConfig(RFC2217.config));
  return false;
}

void RFC2217Subnegotiation(void) {
  if (RFC2217.suboption_overflow || (RFC2217.suboption_len < 2) ||
      (RFC_COM_PORT != RFC2217.suboption[0])) { return; }
  uint8_t command = RFC2217.suboption[1];
  uint8_t value = (RFC2217.suboption_len > 2) ? RFC2217.suboption[2] : 0;
  if (RFC_SET_BAUDRATE == command) {  // Network byte order; zero queries current setting
    if (6 != RFC2217.suboption_len) { return; }
    uint32_t baudrate = (uint32_t(RFC2217.suboption[2]) << 24) | (uint32_t(RFC2217.suboption[3]) << 16) |
                        (uint32_t(RFC2217.suboption[4]) << 8) | RFC2217.suboption[5];
    if ((baudrate >= 50) && (baudrate <= 2000000)) {
      RFC2217Configure(baudrate, RFC2217.config);
    }
    uint8_t reply[4] = { uint8_t(RFC2217.baudrate >> 24), uint8_t(RFC2217.baudrate >> 16),
                         uint8_t(RFC2217.baudrate >> 8), uint8_t(RFC2217.baudrate) };
    RFC2217Reply(command, reply, sizeof(reply));
    return;
  }
  if ((command >= RFC_NOTIFY_LINESTATE) && (command <= RFC_FLOWCONTROL_RESUME)) {
    if ((RFC2217.suboption_len != 2) && (RFC2217.suboption_len != 3)) { return; }
    value = 0;  // No physical line/modem states
    if (RFC_FLOWCONTROL_SUSPEND == command) { RFC2217.suspended = true; }
    if (RFC_FLOWCONTROL_RESUME == command) { RFC2217.suspended = false; }
    RFC2217Reply(command, &value, command <= RFC_NOTIFY_MODEMSTATE ? 1 : 0);
    return;
  }
  if (3 != RFC2217.suboption_len) { return; }
  uint8_t config = RFC2217.config;
  switch (command) {
    case RFC_SET_DATASIZE:
      if ((value >= 5) && (value <= 8)) {
        RFC2217Configure(RFC2217.baudrate, (config & ~3) | (value - 5));
      }
      value = 5 + (RFC2217.config & 3);
      break;
    case RFC_SET_PARITY:  // Mark/space parity unsupported
      if ((value >= RFC_PARITY_NONE) && (value <= RFC_PARITY_EVEN)) {
        uint8_t parity = (RFC_PARITY_NONE == value) ? 0 : ((RFC_PARITY_ODD == value) ? 16 : 8);
        RFC2217Configure(RFC2217.baudrate, (config & 7) | parity);
      }
      value = (RFC2217.config & 16) ? RFC_PARITY_ODD :
              ((RFC2217.config & 8) ? RFC_PARITY_EVEN : RFC_PARITY_NONE);
      break;
    case RFC_SET_STOPSIZE:  // 1.5 stop bits unsupported
      if ((1 == value) || (2 == value)) {
        RFC2217Configure(RFC2217.baudrate, (config & ~4) | ((value - 1) << 2));
      }
      value = 1 + ((RFC2217.config >> 2) & 1);
      break;
    case RFC_SET_CONTROL:
      if (value <= RFC_FLOW_HARDWARE) {
        value = RFC_FLOW_NONE;
      } else if ((value >= RFC_FLOW_QUERY_IN) && (value <= RFC_FLOW_DSR_IN)) {
        value = RFC_FLOW_NONE_IN;
      } else if ((value >= RFC_BREAK_QUERY) && (value <= RFC_RTS_OFF)) {
        uint8_t group = (value - RFC_BREAK_QUERY) / 3;  // Virtual break, DTR, RTS
        uint8_t action = (value - RFC_BREAK_QUERY) % 3;
        uint8_t mask = 1 << group;
        if (1 == action) { RFC2217.control_state |= mask; }
        if (2 == action) { RFC2217.control_state &= ~mask; }
        value = RFC_BREAK_QUERY + group * 3 + ((RFC2217.control_state & mask) ? 1 : 2);
      } else {
        return;
      }
      break;
    case RFC_SET_LINESTATE_MASK:
    case RFC_SET_MODEMSTATE_MASK:
      value = 0;
      break;
    case RFC_PURGE_DATA:
      if ((value < RFC_PURGE_RECEIVE) || (value > RFC_PURGE_BOTH)) { return; }
      // No software TX queue; bytes already handed to the UART cannot be recalled.
      if (value & RFC_PURGE_RECEIVE) {
        int available = TCPSerial->available();
        while (available-- > 0) { TCPSerial->read(); }
      }
      break;
    default:
      return;
  }
  RFC2217Reply(command, &value, 1);
}

void RFC2217Option(uint8_t command, uint8_t option) {
  uint8_t mask = (RFC_BINARY == option) ? 1 :
                 ((RFC_SUPPRESS_GO_AHEAD == option) ? 2 : ((RFC_COM_PORT == option) ? 4 : 0));
  bool local = (RFC_DO == command) || (RFC_DONT == command);
  uint8_t &enabled = local ? RFC2217.local_options : RFC2217.remote_options;
  bool positive = (RFC_DO == command) || (RFC_WILL == command);
  uint8_t response = 0;
  if (positive) {
    if (!mask) {
      response = local ? RFC_WONT : RFC_DONT;
    } else if (!(enabled & mask)) {
      enabled |= mask;
      response = local ? RFC_WILL : RFC_DO;
    }
  } else if (enabled & mask) {
    enabled &= ~mask;
    response = local ? RFC_WONT : RFC_DONT;
  }
  if (response) {
    uint8_t reply[] = { RFC_IAC, response, option };
    RFC2217Write(reply, sizeof(reply));
  }
}

void RFC2217Receive(uint8_t value) {
  switch (RFC2217.parser_state) {
    case RFC_DATA:
      if (RFC_IAC == value) {
        RFC2217.parser_state = RFC_COMMAND;
      } else {
        TCPSerial->write(value);
      }
      break;
    case RFC_COMMAND:
      RFC2217.parser_state = RFC_DATA;
      if (RFC_IAC == value) {
        TCPSerial->write(value);
      } else if (RFC_SB == value) {
        RFC2217.suboption_len = 0;
        RFC2217.suboption_overflow = false;
        RFC2217.parser_state = RFC_SUB;
      } else if ((value >= RFC_WILL) && (value <= RFC_DONT)) {
        RFC2217.telnet_command = value;
        RFC2217.parser_state = RFC_OPTION;
      }
      break;
    case RFC_OPTION:
      RFC2217.parser_state = RFC_DATA;
      RFC2217Option(RFC2217.telnet_command, value);
      break;
    case RFC_SUB_IAC:
      if (RFC_SE == value) {
        RFC2217.parser_state = RFC_DATA;
        RFC2217Subnegotiation();
        break;
      }
      RFC2217.parser_state = RFC_SUB;
      if (RFC_IAC != value) {
        RFC2217.suboption_overflow = true;  // Discard malformed subnegotiation, never send it to UART
      } else if (RFC2217.suboption_len < sizeof(RFC2217.suboption)) {
        RFC2217.suboption[RFC2217.suboption_len++] = value;
      } else {
        RFC2217.suboption_overflow = true;
      }
      break;
    case RFC_SUB:
      if (RFC_IAC == value) {
        RFC2217.parser_state = RFC_SUB_IAC;
      } else if (RFC2217.suboption_len < sizeof(RFC2217.suboption)) {
        RFC2217.suboption[RFC2217.suboption_len++] = value;
      } else {
        RFC2217.suboption_overflow = true;
      }
      break;
  }
}

void RFC2217Loop(void) {
  WiFiClient &client = client_tcp[0];
  if (server_tcp && server_tcp->hasClient()) {
    WiFiClient incoming = server_tcp->available();
    if ((ip_filter_enabled && (ip_filter != incoming.remoteIP())) || client.connected()) {
      incoming.stop();
    } else {
      client.stop();
      client = incoming;
      if (!RFC2217Configure(RFC2217DefaultBaudrate(), 3)) {
        client.stop();
        return;
      }
      RFC2217.parser_state = RFC_DATA;
      RFC2217.suboption_len = 0;
      RFC2217.suboption_overflow = false;
      RFC2217.suspended = false;
      RFC2217.control_state = 0;
      RFC2217.local_options = 0;
      RFC2217.remote_options = 0;
      int available = TCPSerial->available();
      while (available-- > 0) { TCPSerial->read(); }
      // Initiate BINARY and COM-PORT negotiation in both directions.
      RFC2217Option(RFC_DO, RFC_BINARY);
      RFC2217Option(RFC_WILL, RFC_BINARY);
      RFC2217Option(RFC_DO, RFC_COM_PORT);
      RFC2217Option(RFC_WILL, RFC_COM_PORT);
    }
  }
  // Limit synchronous UART writes at low baud rates so other drivers still get serviced.
  for (size_t i = 0; (i < TCP_BRIDGE_BUF_SIZE) && (i <= RFC2217.baudrate / 1000) &&
                     client.connected() && client.available(); i++) {
    int value = client.read();
    if (value >= 0) { RFC2217Receive(value); }
    yield();
  }
  if (client.connected() && RFC2217.suspended) { return; }
  size_t length = 0;
  while ((length + 2 <= TCP_BRIDGE_BUF_SIZE) && TCPSerial->available()) {
    int value = TCPSerial->read();
    if (value < 0) { break; }
    tcp_buf[length++] = value;
    if (RFC_IAC == value) { tcp_buf[length++] = RFC_IAC; }
  }
  if (length && client.connected()) { RFC2217Write(tcp_buf, length); }
}
#endif  // USE_RFC2217

//
// Called at event loop, checks for incoming data from the CC2530
//
void TCPLoop(void)
{
#ifdef USE_RFC2217
  if (RFC2217.active) {
    RFC2217Loop();
    return;
  }
#endif
  uint8_t c;
  bool busy;    // did we transfer some data?
  int32_t buf_len;

  // check for a new client connection
  if ((server_tcp) && (server_tcp->hasClient())) {
    WiFiClient new_client = server_tcp->available();

    // count already connected ports
    uint32_t connected = 0;
    for (uint32_t i=0; i<nitems(client_tcp); i++) {
      WiFiClient &client = client_tcp[i];
      if (client.connected()) {
        connected++;
      }
    }

    AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Got connection from %s (%i already connected)"), new_client.remoteIP().toString().c_str(), connected);
    // Check for IP filtering if it's enabled.
    if (ip_filter_enabled) {
      if (ip_filter != new_client.remoteIP()) {
        AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Rejected due to filtering"));
        new_client.stop();
      } else {
        AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Allowed through filter"));
      }
    }

    // find an empty slot
    uint32_t i;
    for (i=0; i<nitems(client_tcp); i++) {
      WiFiClient &client = client_tcp[i];
      if (!client) {
        client = new_client;
        AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "Adding connection to slot %i"), i);
        break;
      }
    }
    if (i >= nitems(client_tcp)) {
      i = client_next++ % nitems(client_tcp);
      WiFiClient &client = client_tcp[i];
      if (client.connected()) {
        AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "Replacing connection in slot %i, closing connection from %s"), i, client.remoteIP().toString().c_str());
        client.stop();
      }
      client = new_client;
    }
  }

  do {
    busy = false;       // exit loop if no data was transferred

    // start reading the UART, this buffer can quickly overflow
    buf_len = 0;
    while ((buf_len < TCP_BRIDGE_BUF_SIZE) && (TCPSerial->available())) {
      c = TCPSerial->read();
      if (c >= 0) {
        tcp_buf[buf_len++] = c;
        busy = true;
      }
    }
    if (buf_len > 0) {
      AddLog(LOG_LEVEL_DEBUG_MORE, PSTR(D_LOG_TCP "from MCU: %*_H"), buf_len, tcp_buf);

      for (uint32_t i=0; i<nitems(client_tcp); i++) {
        WiFiClient &client = client_tcp[i];
        if (client) { client.write(tcp_buf, buf_len); }
      }
    }

    // handle data received from TCP
    for (uint32_t i=0; i<nitems(client_tcp); i++) {
      WiFiClient &client = client_tcp[i];
      buf_len = 0;
      while (client && (buf_len < TCP_BRIDGE_BUF_SIZE) && (client.available())) {
        c = client.read();
        if (c >= 0) {
          tcp_buf[buf_len++] = c;
          busy = true;
        }
      }
      if (buf_len > 0) {
        AddLog(LOG_LEVEL_DEBUG_MORE, PSTR(D_LOG_TCP "to MCU/%d: %*_H"), i+1, buf_len, tcp_buf);
        TCPSerial->write(tcp_buf, buf_len);
      }
    }

    yield();    // avoid WDT if heavy traffic
  } while (busy);
}

/********************************************************************************************/

void TCPInit(void) {
  if (PinUsed(GPIO_TCP_RX) && PinUsed(GPIO_TCP_TX)) {
    if (0 == (0x80 & Settings->tcp_config)) {  // !0x80 means unitialized
      Settings->tcp_config = 0x80 | ParseSerialConfig("8N1");  // default as 8N1 for backward compatibility
    }
    tcp_buf = (uint8_t*) malloc(TCP_BRIDGE_BUF_SIZE);
    if (!tcp_buf) { 
      AddLog(LOG_LEVEL_ERROR, PSTR(D_LOG_TCP "could not allocate buffer"));
      return;
    }

    if (!Settings->tcp_baudrate) { 
      Settings->tcp_baudrate = 115200 / 300;
    }
    // patch for ESP32S3
#if CONFIG_IDF_TARGET_ESP32S3
    pinMode(Pin(GPIO_TCP_TX), OUTPUT);
    digitalWrite(Pin(GPIO_TCP_TX), HIGH);
    sleep(1);
#endif // CONFIG_IDF_TARGET_ESP32S3
    TCPSerial = new TasmotaSerial(Pin(GPIO_TCP_RX), Pin(GPIO_TCP_TX), TasmotaGlobal.seriallog_level ? 1 : 2, 0, TCP_BRIDGE_BUF_SIZE);   // set a receive buffer of 256 bytes
    tcp_serial = TCPSerial->begin(Settings->tcp_baudrate * 300, ConvertSerialConfig(0x7F & Settings->tcp_config));
    if (PinUsed(GPIO_TCP_TX_EN)) {
      TCPSerial->setTransmitEnablePin(Pin(GPIO_TCP_TX_EN));
      AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "TCP Bridge EN is used on Pin %d"), Pin(GPIO_TCP_TX_EN));
    }
    if (tcp_serial) {
      if (TCPSerial->hardwareSerial()) {
        ClaimSerial();
      }
#ifdef ESP32
      AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "Serial UART%d"), TCPSerial->getUart());
#endif
    } else {
      AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "failed init serial"));
    }
  }
}

/*********************************************************************************************\
 * Commands
\*********************************************************************************************/

bool TCPSerialBegin(void) {
#ifdef USE_RFC2217
  if (RFC2217.active) {
    return RFC2217Configure(Settings->tcp_baudrate * 300, Settings->tcp_config & 0x7F);
  }
#endif
  return TCPSerial->begin(Settings->tcp_baudrate * 300, ConvertSerialConfig(Settings->tcp_config & 0x7F));
}

//
// Commands `TCPStart` and `RFC2217Start`
// Params: port,<IPv4 allow>
//
void TCPStartServer(bool use_rfc2217) {
  int32_t tcp_port = XdrvMailbox.payload;
  if ((tcp_port < 0) || (tcp_port > 65535)) {
    ResponseCmndFailed();
    return;
  }
#ifdef USE_RFC2217
  if ((tcp_port && use_rfc2217) || RFC2217.active) {
    uint32_t baudrate = (tcp_port && use_rfc2217) ? RFC2217DefaultBaudrate() : Settings->tcp_baudrate * 300;
    uint8_t config = (tcp_port && use_rfc2217) ? 3 : Settings->tcp_config & 0x7F;
    if (!TCPSerial->begin(baudrate, ConvertSerialConfig(config))) {
      ResponseCmndFailed();
      return;
    }
    RFC2217.baudrate = baudrate;
    RFC2217.config = config;
  }
  if (use_rfc2217 || RFC2217.active) {
    for (uint32_t i = 0; i < nitems(client_tcp); i++) { client_tcp[i].stop(); }
  }
  RFC2217.active = use_rfc2217 && tcp_port;
#else
  (void)use_rfc2217;
#endif
  if (ArgC() == 2) {
    char sub_string[XdrvMailbox.data_len];
    ip_filter.fromString(ArgV(sub_string, 2));
    ip_filter_enabled = true;
  } else {
    // Disable whitelist if previously set
    ip_filter_enabled = false;
  }

  if (server_tcp) {
    AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Stopping TCP server"));
    server_tcp->stop();
    delete server_tcp;
    server_tcp = nullptr;

    for (uint32_t i=0; i<nitems(client_tcp); i++) {
      WiFiClient &client = client_tcp[i];
      client.stop();
    }
  }
  if (tcp_port > 0) {
    AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Starting TCP server on port %d"), tcp_port);
    if (ip_filter_enabled) {
      AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Filtering %s"), ip_filter.toString().c_str());
    }
    server_tcp = new WiFiServer(tcp_port);
    server_tcp->begin(); // start TCP server
    server_tcp->setNoDelay(true);
  }

  ResponseCmndDone();
}

void CmndTCPStart(void) {
  TCPStartServer(false);
}

#ifdef USE_RFC2217
void CmndRFC2217Start(void) {
  TCPStartServer(true);
}
#endif

void CmndTCPBaudrate(void) {
  if (XdrvMailbox.payload >= 300) {
    XdrvMailbox.payload /= 300;  // Make it a valid baudrate
    if (Settings->tcp_baudrate != XdrvMailbox.payload) {
      Settings->tcp_baudrate = XdrvMailbox.payload;
      if (!TCPSerialBegin()) {
        AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "failed reinit serial"));
      }
    }
  }
  ResponseCmndNumber(Settings->tcp_baudrate * 300);
}

void CmndTCPConfig(void) {
  if (XdrvMailbox.data_len > 0) {
    int8_t serial_config = ParseSerialConfig(XdrvMailbox.data);
    if ((serial_config >= 0) && (Settings->tcp_config != (0x80 | serial_config))) {
      Settings->tcp_config = 0x80 | serial_config; // default 0x00 should be 8N1
      if (!TCPSerialBegin()) {
        AddLog(LOG_LEVEL_DEBUG, PSTR(D_LOG_TCP "failed reinit serial"));
      }
    }
  }
  ResponseCmndChar_P(GetSerialConfig(0x7F & Settings->tcp_config).c_str());
}

//
// Command `Connect`
// Params: port,<IPv4>
//
void CmndTCPConnect(void) {
#ifdef USE_RFC2217
  if (RFC2217.active) {
    ResponseCmndFailed();
    return;
  }
#endif
  int32_t tcp_port = XdrvMailbox.payload;

  if (ArgC() == 2) {
    char sub_string[XdrvMailbox.data_len];
    WiFiClient new_client;
    AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Connecting to %s on port %d"), ArgV(sub_string, 2),tcp_port);
    if (new_client.connect(ArgV(sub_string, 2),tcp_port)) {
      AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "connected!"));
    } else {
      AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "error connecting!"));
    }

    // find an empty slot
    uint32_t i;
    for (i=0; i<nitems(client_tcp); i++) {
      WiFiClient &client = client_tcp[i];
      if (!client) {
        client = new_client;
        break;
      }
    }
    if (i >= nitems(client_tcp)) {
      i = client_next++ % nitems(client_tcp);
      WiFiClient &client = client_tcp[i];
      client.stop();
      client = new_client;
    }
  } else {
    AddLog(LOG_LEVEL_INFO, PSTR(D_LOG_TCP "Usage: port,ip_address"));
  }

  ResponseCmndDone();
}

/*********************************************************************************************\
 * Interface
\*********************************************************************************************/

bool Xdrv41(uint32_t function)
{
  bool result = false;

  if (FUNC_PRE_INIT == function) {
    TCPInit();
  } else if (tcp_serial) {
    switch (function) {
      case FUNC_LOOP:
        TCPLoop();
        break;
      case FUNC_COMMAND:
        result = DecodeCommand(kTCPCommands, TCPCommand);
#ifdef USE_RFC2217
        if (!result) { result = DecodeCommand(kRFC2217Commands, RFC2217Command); }
#endif
        break;
      case FUNC_ACTIVE:
        result = true;
        break;
    }
  }
  return result;
}

#endif // USE_TCP_BRIDGE
