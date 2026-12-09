// WS-Discovery: answers ONVIF "who's out there?" probes on 239.255.255.250:3702 and announces the
// camera with a Hello when it joins the network.

#include "app.h"
#include "lwip/sockets.h"
#include "esp_random.h"

static int s_sock = -1;
static uint32_t s_instanceId = 0;
static uint32_t s_messageNumber = 0;

static const char kHead[] =
  "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
  "<SOAP-ENV:Envelope xmlns:SOAP-ENV=\"http://www.w3.org/2003/05/soap-envelope\""
  " xmlns:wsa=\"http://schemas.xmlsoap.org/ws/2004/08/addressing\""
  " xmlns:d=\"http://schemas.xmlsoap.org/ws/2005/04/discovery\""
  " xmlns:dn=\"http://www.onvif.org/ver10/network/wsdl\""
  " xmlns:tds=\"http://www.onvif.org/ver10/device/wsdl\"><SOAP-ENV:Header>";

static String scopes() {
  String s;
  for (int i = 0; i < scopeCount(); i++) {
    if (i) s += ' ';
    s += scopeAt(i);
  }
  return s;
}

// The parts of Hello and ProbeMatch that describe this camera.
static String endpointBody() {
  String b = "<wsa:EndpointReference><wsa:Address>urn:uuid:";
  b += g_id.uuid;
  b += "</wsa:Address></wsa:EndpointReference><d:Types>dn:NetworkVideoTransmitter tds:Device</d:Types><d:Scopes>";
  b += scopes();
  b += "</d:Scopes><d:XAddrs>";
  b += deviceServiceUrl();
  b += "</d:XAddrs><d:MetadataVersion>1</d:MetadataVersion>";
  return b;
}

static String header(const char *action, const char *to, const String &relatesTo) {
  String h = kHead;
  h += "<wsa:MessageID>urn:uuid:" + newUuid() + "</wsa:MessageID>";
  if (relatesTo.length()) h += "<wsa:RelatesTo>" + relatesTo + "</wsa:RelatesTo>";
  h += "<wsa:To SOAP-ENV:mustUnderstand=\"true\">";
  h += to;
  h += "</wsa:To><wsa:Action SOAP-ENV:mustUnderstand=\"true\">http://schemas.xmlsoap.org/ws/2005/04/discovery/";
  h += action;
  h += "</wsa:Action><d:AppSequence InstanceId=\"" + String(s_instanceId) + "\" MessageNumber=\"" +
       String(++s_messageNumber) + "\"/></SOAP-ENV:Header><SOAP-ENV:Body>";
  return h;
}

static void sendTo(const String &msg, const sockaddr_in &to) {
  if (sendto(s_sock, msg.c_str(), msg.length(), 0, (const sockaddr *)&to, sizeof to) < 0) {
    logf("discovery: send failed, errno %d", errno);
  }
}

void discoverySendHello() {
  if (s_sock < 0) return;
  String m = header("Hello", "urn:schemas-xmlsoap-org:ws:2005:04:discovery", String());
  m += "<d:Hello>" + endpointBody() + "</d:Hello></SOAP-ENV:Body></SOAP-ENV:Envelope>";
  sockaddr_in to = {};
  to.sin_family = AF_INET;
  to.sin_port = htons(3702);
  to.sin_addr.s_addr = inet_addr("239.255.255.250");
  sendTo(m, to);
  logf("discovery: announced %s", deviceServiceUrl().c_str());
}

static void discoveryTask(void *) {
  const size_t cap = 4096;
  char *buf = (char *)malloc(cap);
  for (;;) {
    sockaddr_in from;
    socklen_t fl = sizeof from;
    int n = recvfrom(s_sock, buf, cap - 1, 0, (sockaddr *)&from, &fl);
    if (n <= 0) continue;  // 1 s receive timeout
    buf[n] = 0;
    String msg(buf);
    int ts, cs, ce;
    if (!findElement(msg, "Probe", 0, ts, cs, ce)) continue;
    String types = xmlText(msg.substring(cs, ce), "Types");
    if (types.length() && types.indexOf("NetworkVideoTransmitter") < 0 && types.indexOf("Device") < 0) continue;

    String reply = header("ProbeMatches", "http://schemas.xmlsoap.org/ws/2004/08/addressing/role/anonymous",
                          xmlText(msg, "MessageID"));
    reply += "<d:ProbeMatches><d:ProbeMatch>" + endpointBody() +
             "</d:ProbeMatch></d:ProbeMatches></SOAP-ENV:Body></SOAP-ENV:Envelope>";
    // Spread replies out a little, as the spec asks, so many devices don't answer at once.
    vTaskDelay(pdMS_TO_TICKS(esp_random() % 200));
    sendTo(reply, from);
    char ip[16];
    inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip);
    logf("discovery: answered a probe from %s", ip);
  }
}

void discoveryBegin() {
  s_instanceId = esp_random() & 0x7FFFFFFF;
  s_sock = socket(AF_INET, SOCK_DGRAM, 0);
  if (s_sock < 0) {
    logf("discovery: no socket available");
    return;
  }
  int one = 1;
  setsockopt(s_sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(3702);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(s_sock, (sockaddr *)&a, sizeof a) < 0) {
    logf("discovery: could not bind port 3702");
    close(s_sock);
    s_sock = -1;
    return;
  }
  ip_mreq m = {};
  m.imr_multiaddr.s_addr = inet_addr("239.255.255.250");
  m.imr_interface.s_addr = htonl(INADDR_ANY);
  if (setsockopt(s_sock, IPPROTO_IP, IP_ADD_MEMBERSHIP, &m, sizeof m) < 0) {
    logf("discovery: could not join the multicast group, errno %d", errno);
  }
  timeval tv = {1, 0};
  setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  xTaskCreate(discoveryTask, "discovery", 3072, nullptr, 3, nullptr);
  logf("discovery: listening for ONVIF probes");
}
