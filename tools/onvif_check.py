#!/usr/bin/env python3
"""Check a camera's ONVIF support the way an NVR would: discovery, then the device and media services.

  onvif_check.py <camera-ip> <user> <password>
  onvif_check.py --discover          only send a WS-Discovery probe and list who answers
"""
import base64
import datetime
import hashlib
import os
import re
import socket
import sys
import urllib.error
import urllib.request
import uuid

ENV = ('<?xml version="1.0" encoding="UTF-8"?>'
       '<s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope" '
       'xmlns:tds="http://www.onvif.org/ver10/device/wsdl" xmlns:trt="http://www.onvif.org/ver10/media/wsdl" '
       'xmlns:wsse="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-secext-1.0.xsd" '
       'xmlns:wsu="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-utility-1.0.xsd">'
       '<s:Header>{header}</s:Header><s:Body>{body}</s:Body></s:Envelope>')


def security_header(user, password):
    nonce = os.urandom(16)
    created = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.000Z")
    digest = base64.b64encode(hashlib.sha1(nonce + created.encode() + password.encode()).digest()).decode()
    return ('<wsse:Security s:mustUnderstand="1"><wsse:UsernameToken>'
            f'<wsse:Username>{user}</wsse:Username>'
            '<wsse:Password Type="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-username-token-profile-1.0'
            f'#PasswordDigest">{digest}</wsse:Password>'
            '<wsse:Nonce EncodingType="http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-soap-message-security-1.0'
            f'#Base64Binary">{base64.b64encode(nonce).decode()}</wsse:Nonce>'
            f'<wsu:Created>{created}</wsu:Created></wsse:UsernameToken></wsse:Security>')


def call(url, body, header=""):
    data = ENV.format(header=header, body=body).encode()
    req = urllib.request.Request(url, data, {"Content-Type": "application/soap+xml; charset=utf-8"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read().decode()
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode()


def text(xml, tag):
    m = re.search(rf"<[\w.-]*:?{tag}[^>]*>([^<]*)</", xml)
    return m.group(1) if m else None


def discover(timeout=3):
    msg = ('<?xml version="1.0" encoding="UTF-8"?><s:Envelope xmlns:s="http://www.w3.org/2003/05/soap-envelope" '
           'xmlns:a="http://schemas.xmlsoap.org/ws/2004/08/addressing" '
           'xmlns:d="http://schemas.xmlsoap.org/ws/2005/04/discovery" xmlns:dn="http://www.onvif.org/ver10/network/wsdl">'
           f'<s:Header><a:MessageID>urn:uuid:{uuid.uuid4()}</a:MessageID>'
           '<a:To>urn:schemas-xmlsoap-org:ws:2005:04:discovery</a:To>'
           '<a:Action>http://schemas.xmlsoap.org/ws/2005/04/discovery/Probe</a:Action></s:Header>'
           '<s:Body><d:Probe><d:Types>dn:NetworkVideoTransmitter</d:Types></d:Probe></s:Body></s:Envelope>')
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
    s.settimeout(timeout)
    s.sendto(msg.encode(), ("239.255.255.250", 3702))
    found = []
    try:
        while True:
            data, addr = s.recvfrom(65535)
            xml = data.decode(errors="replace")
            if "ProbeMatch" in xml:
                found.append((addr[0], text(xml, "XAddrs"), text(xml, "Scopes")))
    except socket.timeout:
        pass
    return found


def main():
    if len(sys.argv) == 2 and sys.argv[1] == "--discover":
        for ip, xaddr, scopes in discover():
            print(f"{ip}: {xaddr}\n    {scopes}")
        return
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    ip, user, password = sys.argv[1:]
    dev = f"http://{ip}/onvif/device_service"
    media = f"http://{ip}/onvif/media_service"
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {name}{('  ' + detail) if detail else ''}")

    found = [f for f in discover() if f[0] == ip]
    check("WS-Discovery probe answered", found, found[0][1] if found else "no ProbeMatch from this IP")

    st, x = call(dev, "<tds:GetSystemDateAndTime/>")
    check("GetSystemDateAndTime (no login)", st == 200 and "UTCDateTime" in x, f"year {text(x, 'Year')}")

    st, x = call(dev, "<tds:GetDeviceInformation/>")
    check("GetDeviceInformation refused without login", st == 400 and "NotAuthorized" in x, f"HTTP {st}")

    st, x = call(dev, "<tds:GetDeviceInformation/>", security_header(user, password + "x"))
    check("GetDeviceInformation refused with wrong password", st == 400 and "NotAuthorized" in x, f"HTTP {st}")

    auth = lambda: security_header(user, password)  # noqa: E731 - fresh nonce per call
    st, x = call(dev, "<tds:GetDeviceInformation/>", auth())
    check("GetDeviceInformation (digest login)", st == 200, f"{text(x, 'Model')} fw {text(x, 'FirmwareVersion')}")

    st, x = call(dev, "<tds:GetCapabilities><tds:Category>All</tds:Category></tds:GetCapabilities>", auth())
    check("GetCapabilities", st == 200 and "media_service" in x)

    st, x = call(dev, "<tds:GetServices><tds:IncludeCapability>true</tds:IncludeCapability></tds:GetServices>", auth())
    check("GetServices", st == 200 and x.count("<tds:Service>") == 2)

    for action in ("GetScopes", "GetNetworkInterfaces", "GetHostname", "GetDNS", "GetNTP", "GetNetworkProtocols"):
        st, x = call(dev, f"<tds:{action}/>", auth())
        check(action, st == 200)

    st, x = call(media, "<trt:GetProfiles/>", auth())
    check("GetProfiles", st == 200 and "Profile_1" in x,
          f"{text(x, 'Encoding')} {text(x, 'Width')}x{text(x, 'Height')} @ {text(x, 'FrameRateLimit')} fps")

    body = ('<trt:GetStreamUri><trt:StreamSetup><tt:Stream xmlns:tt="http://www.onvif.org/ver10/schema">RTP-Unicast'
            '</tt:Stream><tt:Transport xmlns:tt="http://www.onvif.org/ver10/schema"><tt:Protocol>RTSP</tt:Protocol>'
            '</tt:Transport></trt:StreamSetup><trt:ProfileToken>Profile_1</trt:ProfileToken></trt:GetStreamUri>')
    st, x = call(media, body, auth())
    check("GetStreamUri", st == 200 and (text(x, "Uri") or "").startswith("rtsp://"), text(x, "Uri") or "")

    st, x = call(media, "<trt:GetSnapshotUri><trt:ProfileToken>Profile_1</trt:ProfileToken></trt:GetSnapshotUri>",
                 auth())
    check("GetSnapshotUri", st == 200 and "snapshot.jpg" in x, text(x, "Uri") or "")

    for action in ("GetVideoSources", "GetVideoEncoderConfigurations", "GetVideoSourceConfigurations",
                   "GetAudioSources", "GetServiceCapabilities"):
        st, x = call(media, f"<trt:{action}/>", auth())
        check(f"media {action}", st == 200)

    st, x = call(dev, "<tds:GetSomethingMadeUp/>", auth())
    check("unknown action gives a SOAP fault", st == 500 and "ActionNotSupported" in x)

    print("\nAll checks passed." if ok else "\nSome checks FAILED.")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
