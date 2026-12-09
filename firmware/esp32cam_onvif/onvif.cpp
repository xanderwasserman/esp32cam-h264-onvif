// ONVIF Profile S subset: the Device and Media (ver10) services, enough for an NVR to find the
// camera, read its profile and get the RTSP and snapshot URLs.

#include "app.h"
#include <WiFi.h>
#include <time.h>

static const char kEnvHead[] =
  "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
  "<SOAP-ENV:Envelope xmlns:SOAP-ENV=\"http://www.w3.org/2003/05/soap-envelope\""
  " xmlns:tt=\"http://www.onvif.org/ver10/schema\""
  " xmlns:tds=\"http://www.onvif.org/ver10/device/wsdl\""
  " xmlns:trt=\"http://www.onvif.org/ver10/media/wsdl\""
  " xmlns:ter=\"http://www.onvif.org/ver10/error\"><SOAP-ENV:Body>";
static const char kEnvTail[] = "</SOAP-ENV:Body></SOAP-ENV:Envelope>";

static const char kDeviceNs[] = "http://www.onvif.org/ver10/device/wsdl";
static const char kMediaNs[] = "http://www.onvif.org/ver10/media/wsdl";

// ---------------------------------------------------------------------------------------------
// Small builders

static void el(String &o, const char *name, const String &v) {
  o += '<';
  o += name;
  o += '>';
  o += v;
  o += "</";
  o += name;
  o += '>';
}
static void el(String &o, const char *name, const char *v) {
  el(o, name, String(v));
}
static void eln(String &o, const char *name, long v) {
  el(o, name, String(v));
}

static void beginResponse(String &o, const char *action, const char *prefix) {
  o += kEnvHead;
  o += '<';
  o += prefix;
  o += ':';
  o += action;
  o += "Response>";
}
static void endResponse(String &o, const char *action, const char *prefix) {
  o += "</";
  o += prefix;
  o += ':';
  o += action;
  o += "Response>";
  o += kEnvTail;
}

static int fault(String &o, const char *code, const char *subcode, const char *reason, int status) {
  o = kEnvHead;
  o += "<SOAP-ENV:Fault><SOAP-ENV:Code><SOAP-ENV:Value>";
  o += code;
  o += "</SOAP-ENV:Value><SOAP-ENV:Subcode><SOAP-ENV:Value>";
  o += subcode;
  o += "</SOAP-ENV:Value></SOAP-ENV:Subcode></SOAP-ENV:Code><SOAP-ENV:Reason><SOAP-ENV:Text xml:lang=\"en\">";
  o += reason;
  o += "</SOAP-ENV:Text></SOAP-ENV:Reason></SOAP-ENV:Fault>";
  o += kEnvTail;
  return status;
}

static int onvifQuality() {
  return (63 - CAM_JPEG_QUALITY) * 100 / 63;
}

static void resolution(String &o) {
  o += "<tt:Resolution>";
  eln(o, "tt:Width", frameWidth());
  eln(o, "tt:Height", frameHeight());
  o += "</tt:Resolution>";
}

static void videoSourceConfig(String &o) {
  el(o, "tt:Name", "VideoSourceConfig");
  eln(o, "tt:UseCount", 1);
  el(o, "tt:SourceToken", "VideoSource_1");
  o += "<tt:Bounds x=\"0\" y=\"0\" width=\"" + String(frameWidth()) + "\" height=\"" + String(frameHeight()) + "\"/>";
}

static void videoEncoderConfig(String &o) {
  el(o, "tt:Name", "VideoEncoder_1");
  eln(o, "tt:UseCount", 1);
  el(o, "tt:Encoding", VIDEO_H264 ? "H264" : "JPEG");
  resolution(o);
  eln(o, "tt:Quality", onvifQuality());
  o += "<tt:RateControl>";
  eln(o, "tt:FrameRateLimit", CAM_MAX_FPS);
  eln(o, "tt:EncodingInterval", 1);
  eln(o, "tt:BitrateLimit", VIDEO_H264 ? H264_TARGET_KBPS : 6000);  // kbit/s
  o += "</tt:RateControl>";
#if VIDEO_H264
  o += "<tt:H264>";
  eln(o, "tt:GovLength", CAM_MAX_FPS * H264_GOP_SECONDS);
  o += "<tt:H264Profile>Baseline</tt:H264Profile></tt:H264>";
#endif
  o += "<tt:Multicast><tt:Address><tt:Type>IPv4</tt:Type><tt:IPv4Address>0.0.0.0</tt:IPv4Address></tt:Address>"
       "<tt:Port>0</tt:Port><tt:TTL>1</tt:TTL><tt:AutoStart>false</tt:AutoStart></tt:Multicast>";
  el(o, "tt:SessionTimeout", "PT60S");
}

static void profile(String &o, const char *wrapper) {
  o += '<';
  o += wrapper;
  o += " token=\"Profile_1\" fixed=\"true\">";
  el(o, "tt:Name", "MainStream");
  o += "<tt:VideoSourceConfiguration token=\"VideoSourceConfig_1\">";
  videoSourceConfig(o);
  o += "</tt:VideoSourceConfiguration><tt:VideoEncoderConfiguration token=\"VideoEncoder_1\">";
  videoEncoderConfig(o);
  o += "</tt:VideoEncoderConfiguration>";
  o += "</";
  o += wrapper;
  o += '>';
}

static void deviceServiceCaps(String &o, const char *tagName) {
  o += '<';
  o += tagName;
  o += "><tds:Network IPFilter=\"false\" ZeroConfiguration=\"false\" IPVersion6=\"false\" DynDNS=\"false\""
       " Dot11Configuration=\"false\" HostnameFromDHCP=\"false\" NTP=\"0\"/>"
       "<tds:Security TLS1.0=\"false\" TLS1.1=\"false\" TLS1.2=\"false\" OnboardKeyGeneration=\"false\""
       " AccessPolicyConfig=\"false\" DefaultAccessPolicy=\"false\" Dot1X=\"false\" RemoteUserHandling=\"false\""
       " X.509Token=\"false\" SAMLToken=\"false\" KerberosToken=\"false\" UsernameToken=\"true\" HttpDigest=\"false\""
       " RELToken=\"false\"/>"
       "<tds:System DiscoveryResolve=\"false\" DiscoveryBye=\"false\" RemoteDiscovery=\"false\" SystemBackup=\"false\""
       " SystemLogging=\"false\" FirmwareUpgrade=\"false\" HttpFirmwareUpgrade=\"false\" HttpSystemBackup=\"false\""
       " HttpSystemLogging=\"false\" HttpSupportInformation=\"false\"/></";
  o += tagName;
  o += '>';
}

static void mediaServiceCaps(String &o, const char *tagName) {
  o += '<';
  o += tagName;
  o += " SnapshotUri=\"true\" Rotation=\"false\" VideoSourceMode=\"false\" OSD=\"false\">"
       "<trt:ProfileCapabilities MaximumNumberOfProfiles=\"1\"/>"
       "<trt:StreamingCapabilities RTPMulticast=\"false\" RTP_TCP=\"true\" RTP_RTSP_TCP=\"true\""
       " NonAggregateControl=\"false\" NoRTSPStreaming=\"false\"/></";
  o += tagName;
  o += '>';
}

static void dateTime(String &o, const struct tm &t) {
  o += "<tt:Time>";
  eln(o, "tt:Hour", t.tm_hour);
  eln(o, "tt:Minute", t.tm_min);
  eln(o, "tt:Second", t.tm_sec);
  o += "</tt:Time><tt:Date>";
  eln(o, "tt:Year", t.tm_year + 1900);
  eln(o, "tt:Month", t.tm_mon + 1);
  eln(o, "tt:Day", t.tm_mday);
  o += "</tt:Date>";
}

static int prefixLength(IPAddress mask) {
  uint32_t m = (uint32_t)mask;
  int n = 0;
  while (m) {
    n += m & 1;
    m >>= 1;
  }
  return n;
}

// ---------------------------------------------------------------------------------------------
// Request parsing

// Finds the first element inside the SOAP Body: its local name and namespace URI.
static void soapAction(const String &x, String &name, String &ns) {
  int ts, cs, ce;
  if (!findElement(x, "Body", 0, ts, cs, ce)) return;
  int p = cs;
  for (;;) {
    p = x.indexOf('<', p);
    if (p < 0 || p >= ce) return;
    if (x[p + 1] == '!' || x[p + 1] == '?') {
      p++;
      continue;
    }
    break;
  }
  int e = p + 1;
  while (e < (int)x.length() && !isspace((unsigned char)x[e]) && x[e] != '>' && x[e] != '/') e++;
  String q = x.substring(p + 1, e);
  int colon = q.indexOf(':');
  String prefix = colon >= 0 ? q.substring(0, colon) : String();
  name = colon >= 0 ? q.substring(colon + 1) : q;

  String key = prefix.length() ? "xmlns:" + prefix + "=" : String("xmlns=");
  int gt = x.indexOf('>', p);
  int k = x.substring(p, gt < 0 ? x.length() : gt).indexOf(key);
  k = k >= 0 ? k + p : x.indexOf(key);
  if (k >= 0) {
    int s = k + key.length();
    char quote = x[s];
    int end = x.indexOf(quote, s + 1);
    if (end > s) ns = x.substring(s + 1, end);
  }
}

static bool flagTrue(const String &req, const char *element) {
  String v = xmlText(req, element);
  return v == "true" || v == "1";
}

static bool allowedWithoutLogin(const String &a) {
  return a == "GetSystemDateAndTime" || a == "GetCapabilities" || a == "GetServices" ||
         a == "GetServiceCapabilities" || a == "GetWsdlUrl" || a == "GetHostname" || a == "GetEndpointReference";
}

// ---------------------------------------------------------------------------------------------
// Device service

static bool deviceAction(const String &a, const String &req, String &o) {
  const char *P = "tds";
  if (a == "GetSystemDateAndTime") {
    time_t now = time(nullptr);
    struct tm t;
    gmtime_r(&now, &t);
    beginResponse(o, a.c_str(), P);
    o += "<tds:SystemDateAndTime><tt:DateTimeType>NTP</tt:DateTimeType><tt:DaylightSavings>false</tt:DaylightSavings>"
         "<tt:TimeZone><tt:TZ>UTC0</tt:TZ></tt:TimeZone><tt:UTCDateTime>";
    dateTime(o, t);
    o += "</tt:UTCDateTime><tt:LocalDateTime>";
    dateTime(o, t);
    o += "</tt:LocalDateTime></tds:SystemDateAndTime>";
  } else if (a == "GetDeviceInformation") {
    beginResponse(o, a.c_str(), P);
    el(o, "tds:Manufacturer", "DIY");
    el(o, "tds:Model", "ESP32-CAM OV2640");
    el(o, "tds:FirmwareVersion", FW_VERSION);
    el(o, "tds:SerialNumber", g_id.serial);
    el(o, "tds:HardwareId", "ESP32-CAM");
  } else if (a == "GetCapabilities") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:Capabilities><tt:Device>";
    el(o, "tt:XAddr", deviceServiceUrl());
    o += "<tt:Network><tt:IPFilter>false</tt:IPFilter><tt:ZeroConfiguration>false</tt:ZeroConfiguration>"
         "<tt:IPVersion6>false</tt:IPVersion6><tt:DynDNS>false</tt:DynDNS></tt:Network>"
         "<tt:System><tt:DiscoveryResolve>false</tt:DiscoveryResolve><tt:DiscoveryBye>false</tt:DiscoveryBye>"
         "<tt:RemoteDiscovery>false</tt:RemoteDiscovery><tt:SystemBackup>false</tt:SystemBackup>"
         "<tt:SystemLogging>false</tt:SystemLogging><tt:FirmwareUpgrade>false</tt:FirmwareUpgrade>"
         "<tt:SupportedVersions><tt:Major>2</tt:Major><tt:Minor>5</tt:Minor></tt:SupportedVersions></tt:System>"
         "<tt:IO><tt:InputConnectors>0</tt:InputConnectors><tt:RelayOutputs>0</tt:RelayOutputs></tt:IO>"
         "<tt:Security><tt:TLS1.1>false</tt:TLS1.1><tt:TLS1.2>false</tt:TLS1.2>"
         "<tt:OnboardKeyGeneration>false</tt:OnboardKeyGeneration><tt:AccessPolicyConfig>false</tt:AccessPolicyConfig>"
         "<tt:X.509Token>false</tt:X.509Token><tt:SAMLToken>false</tt:SAMLToken>"
         "<tt:KerberosToken>false</tt:KerberosToken><tt:RELToken>false</tt:RELToken></tt:Security>"
         "</tt:Device><tt:Media>";
    el(o, "tt:XAddr", mediaServiceUrl());
    o += "<tt:StreamingCapabilities><tt:RTPMulticast>false</tt:RTPMulticast><tt:RTP_TCP>true</tt:RTP_TCP>"
         "<tt:RTP_RTSP_TCP>true</tt:RTP_RTSP_TCP></tt:StreamingCapabilities></tt:Media></tds:Capabilities>";
  } else if (a == "GetServices") {
    bool caps = flagTrue(req, "IncludeCapability");
    beginResponse(o, a.c_str(), P);
    o += "<tds:Service>";
    el(o, "tds:Namespace", kDeviceNs);
    el(o, "tds:XAddr", deviceServiceUrl());
    if (caps) {
      o += "<tds:Capabilities>";
      deviceServiceCaps(o, "tds:Capabilities");
      o += "</tds:Capabilities>";
    }
    o += "<tds:Version><tt:Major>2</tt:Major><tt:Minor>5</tt:Minor></tds:Version></tds:Service><tds:Service>";
    el(o, "tds:Namespace", kMediaNs);
    el(o, "tds:XAddr", mediaServiceUrl());
    if (caps) {
      o += "<tds:Capabilities>";
      mediaServiceCaps(o, "trt:Capabilities");
      o += "</tds:Capabilities>";
    }
    o += "<tds:Version><tt:Major>2</tt:Major><tt:Minor>5</tt:Minor></tds:Version></tds:Service>";
  } else if (a == "GetServiceCapabilities") {
    beginResponse(o, a.c_str(), P);
    deviceServiceCaps(o, "tds:Capabilities");
  } else if (a == "GetScopes") {
    beginResponse(o, a.c_str(), P);
    for (int i = 0; i < scopeCount(); i++) {
      o += "<tds:Scopes><tt:ScopeDef>Fixed</tt:ScopeDef>";
      el(o, "tt:ScopeItem", scopeAt(i));
      o += "</tds:Scopes>";
    }
  } else if (a == "GetHostname") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:HostnameInformation><tt:FromDHCP>false</tt:FromDHCP>";
    el(o, "tt:Name", g_id.hostname);
    o += "</tds:HostnameInformation>";
  } else if (a == "GetNetworkInterfaces") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:NetworkInterfaces token=\"wlan0\"><tt:Enabled>true</tt:Enabled><tt:Info><tt:Name>wlan0</tt:Name>";
    el(o, "tt:HwAddress", g_id.mac);
    o += "<tt:MTU>1500</tt:MTU></tt:Info><tt:IPv4><tt:Enabled>true</tt:Enabled><tt:Config><tt:FromDHCP>";
    el(o, "tt:Address", ipString());
    eln(o, "tt:PrefixLength", prefixLength(WiFi.subnetMask()));
    o += "</tt:FromDHCP><tt:DHCP>true</tt:DHCP></tt:Config></tt:IPv4></tds:NetworkInterfaces>";
  } else if (a == "GetNetworkProtocols") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:NetworkProtocols><tt:Name>HTTP</tt:Name><tt:Enabled>true</tt:Enabled>";
    eln(o, "tt:Port", HTTP_PORT);
    o += "</tds:NetworkProtocols><tds:NetworkProtocols><tt:Name>RTSP</tt:Name><tt:Enabled>true</tt:Enabled>";
    eln(o, "tt:Port", RTSP_PORT);
    o += "</tds:NetworkProtocols>";
  } else if (a == "GetNetworkDefaultGateway") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:NetworkGateway>";
    el(o, "tt:IPv4Address", WiFi.gatewayIP().toString());
    o += "</tds:NetworkGateway>";
  } else if (a == "GetDNS") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:DNSInformation><tt:FromDHCP>true</tt:FromDHCP><tt:DNSFromDHCP><tt:Type>IPv4</tt:Type>";
    el(o, "tt:IPv4Address", WiFi.dnsIP().toString());
    o += "</tt:DNSFromDHCP></tds:DNSInformation>";
  } else if (a == "GetNTP") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:NTPInformation><tt:FromDHCP>false</tt:FromDHCP><tt:NTPManual><tt:Type>DNS</tt:Type>"
         "<tt:DNSname>pool.ntp.org</tt:DNSname></tt:NTPManual></tds:NTPInformation>";
  } else if (a == "GetDiscoveryMode") {
    beginResponse(o, a.c_str(), P);
    el(o, "tds:DiscoveryMode", "Discoverable");
  } else if (a == "GetUsers") {
    beginResponse(o, a.c_str(), P);
    o += "<tds:User>";
    el(o, "tt:Username", ONVIF_USER);
    el(o, "tt:UserLevel", "Administrator");
    o += "</tds:User>";
  } else if (a == "GetWsdlUrl") {
    beginResponse(o, a.c_str(), P);
    el(o, "tds:WsdlUrl", "http://www.onvif.org/");
  } else if (a == "GetRelayOutputs" || a == "GetZeroConfiguration" || a == "GetIPAddressFilter") {
    beginResponse(o, a.c_str(), P);
  } else if (a == "SystemReboot") {
    beginResponse(o, a.c_str(), P);
    el(o, "tds:Message", "Rebooting");
    logf("onvif: reboot requested");
    rebootSoon();
  } else if (a.startsWith("Set") || a.startsWith("Add") || a.startsWith("Remove") || a.startsWith("Create") ||
             a.startsWith("Delete")) {
    // Accept and ignore configuration changes; the camera's settings live in the firmware.
    beginResponse(o, a.c_str(), P);
  } else {
    return false;
  }
  endResponse(o, a.c_str(), P);
  return true;
}

// ---------------------------------------------------------------------------------------------
// Media service

static bool mediaAction(const String &a, const String &req, String &o) {
  const char *P = "trt";
  if (a == "GetServiceCapabilities") {
    beginResponse(o, a.c_str(), P);
    mediaServiceCaps(o, "trt:Capabilities");
  } else if (a == "GetProfiles") {
    beginResponse(o, a.c_str(), P);
    profile(o, "trt:Profiles");
  } else if (a == "GetProfile") {
    beginResponse(o, a.c_str(), P);
    profile(o, "trt:Profile");
  } else if (a == "GetVideoSources") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:VideoSources token=\"VideoSource_1\">";
    eln(o, "tt:Framerate", CAM_MAX_FPS);
    resolution(o);
    o += "</trt:VideoSources>";
  } else if (a == "GetVideoSourceConfigurations" || a == "GetCompatibleVideoSourceConfigurations") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Configurations token=\"VideoSourceConfig_1\">";
    videoSourceConfig(o);
    o += "</trt:Configurations>";
  } else if (a == "GetVideoSourceConfiguration") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Configuration token=\"VideoSourceConfig_1\">";
    videoSourceConfig(o);
    o += "</trt:Configuration>";
  } else if (a == "GetVideoEncoderConfigurations" || a == "GetCompatibleVideoEncoderConfigurations") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Configurations token=\"VideoEncoder_1\">";
    videoEncoderConfig(o);
    o += "</trt:Configurations>";
  } else if (a == "GetVideoEncoderConfiguration") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Configuration token=\"VideoEncoder_1\">";
    videoEncoderConfig(o);
    o += "</trt:Configuration>";
  } else if (a == "GetVideoEncoderConfigurationOptions") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Options><tt:QualityRange><tt:Min>0</tt:Min><tt:Max>100</tt:Max></tt:QualityRange>";
    o += VIDEO_H264 ? "<tt:H264>" : "<tt:JPEG>";
    o += "<tt:ResolutionsAvailable>";
    eln(o, "tt:Width", frameWidth());
    eln(o, "tt:Height", frameHeight());
    o += "</tt:ResolutionsAvailable>";
#if VIDEO_H264
    o += "<tt:GovLengthRange>";
    eln(o, "tt:Min", CAM_MAX_FPS * H264_GOP_SECONDS);
    eln(o, "tt:Max", CAM_MAX_FPS * H264_GOP_SECONDS);
    o += "</tt:GovLengthRange>";
#endif
    o += "<tt:FrameRateRange><tt:Min>1</tt:Min>";
    eln(o, "tt:Max", CAM_MAX_FPS);
    o += "</tt:FrameRateRange><tt:EncodingIntervalRange><tt:Min>1</tt:Min><tt:Max>1</tt:Max>"
         "</tt:EncodingIntervalRange>";
#if VIDEO_H264
    o += "<tt:H264ProfilesSupported>Baseline</tt:H264ProfilesSupported></tt:H264>";
#else
    o += "</tt:JPEG>";
#endif
    o += "</trt:Options>";
  } else if (a == "GetVideoSourceConfigurationOptions") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:Options><tt:BoundsRange><tt:XRange><tt:Min>0</tt:Min><tt:Max>0</tt:Max></tt:XRange>"
         "<tt:YRange><tt:Min>0</tt:Min><tt:Max>0</tt:Max></tt:YRange><tt:WidthRange>";
    eln(o, "tt:Min", frameWidth());
    eln(o, "tt:Max", frameWidth());
    o += "</tt:WidthRange><tt:HeightRange>";
    eln(o, "tt:Min", frameHeight());
    eln(o, "tt:Max", frameHeight());
    o += "</tt:HeightRange></tt:BoundsRange>";
    el(o, "tt:VideoSourceTokensAvailable", "VideoSource_1");
    o += "</trt:Options>";
  } else if (a == "GetGuaranteedNumberOfVideoEncoderInstances") {
    beginResponse(o, a.c_str(), P);
    eln(o, "trt:TotalNumber", 1);
    eln(o, VIDEO_H264 ? "trt:H264" : "trt:JPEG", 1);
  } else if (a == "GetStreamUri") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:MediaUri>";
    el(o, "tt:Uri", rtspUrl());
    o += "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
         "<tt:Timeout>PT0S</tt:Timeout></trt:MediaUri>";
  } else if (a == "GetSnapshotUri") {
    beginResponse(o, a.c_str(), P);
    o += "<trt:MediaUri>";
    el(o, "tt:Uri", snapshotUrl());
    o += "<tt:InvalidAfterConnect>false</tt:InvalidAfterConnect><tt:InvalidAfterReboot>false</tt:InvalidAfterReboot>"
         "<tt:Timeout>PT0S</tt:Timeout></trt:MediaUri>";
  } else if (a.startsWith("GetAudio") || a == "GetVideoAnalyticsConfigurations" || a == "GetMetadataConfigurations" ||
             a == "GetCompatibleMetadataConfigurations" || a == "GetCompatibleAudioSourceConfigurations" ||
             a == "GetCompatibleAudioEncoderConfigurations" || a == "GetOSDs") {
    // No audio, analytics, metadata or overlays: an empty list.
    beginResponse(o, a.c_str(), P);
  } else if (a.startsWith("Set") || a.startsWith("Add") || a.startsWith("Remove") || a == "StartMulticastStreaming" ||
             a == "StopMulticastStreaming" || a == "SetSynchronizationPoint") {
    beginResponse(o, a.c_str(), P);
  } else {
    return false;
  }
  endResponse(o, a.c_str(), P);
  return true;
}

// ---------------------------------------------------------------------------------------------

int onvifHandle(const String &req, const char *clientIp, String &out) {
  String action, ns;
  soapAction(req, action, ns);
  if (action.isEmpty()) {
    logf("onvif: unreadable request from %s", clientIp);
    return fault(out, "SOAP-ENV:Sender", "ter:WellFormed", "Could not read the SOAP request", 400);
  }

  if (ONVIF_REQUIRE_AUTH && !allowedWithoutLogin(action) && !wsseCheck(req)) {
    bool sentToken = req.indexOf("UsernameToken") >= 0;
    logf("onvif: %s from %s refused: %s", action.c_str(), clientIp,
         sentToken ? "wrong username or password" : "no username/password sent");
    return fault(out, "SOAP-ENV:Sender", "ter:NotAuthorized", "Sender not authorized", 400);
  }

  out.reserve(3072);
  bool media = ns.indexOf("/media/") >= 0;
  bool handled = media ? mediaAction(action, req, out) : deviceAction(action, req, out);
  if (!handled && ns.isEmpty()) handled = mediaAction(action, req, out);
  if (!handled) {
    logf("onvif: %s (%s) from %s is not supported", action.c_str(), ns.c_str(), clientIp);
    return fault(out, "SOAP-ENV:Receiver", "ter:ActionNotSupported", "Action not supported", 500);
  }
  logf("onvif: %s from %s", action.c_str(), clientIp);
  return 200;
}
