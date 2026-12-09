#include "app.h"
#include <MD5Builder.h>
#include "mbedtls/base64.h"
#include "mbedtls/sha1.h"

String base64Encode(const uint8_t *data, size_t len) {
  size_t outLen = 0;
  size_t cap = 4 * ((len + 2) / 3) + 1;
  char *buf = (char *)malloc(cap);
  if (!buf) return String();
  if (mbedtls_base64_encode((unsigned char *)buf, cap, &outLen, data, len) != 0) outLen = 0;
  buf[outLen] = 0;
  String s(buf);
  free(buf);
  return s;
}

String md5Hex(const String &s) {
  MD5Builder m;
  m.begin();
  m.add(s);
  m.calculate();
  return m.toString();
}

// ONVIF WS-Security UsernameToken. PasswordDigest = Base64(SHA1(nonce + created + password)).
bool wsseCheck(const String &soap) {
  int ts, cs, ce;
  if (!findElement(soap, "UsernameToken", 0, ts, cs, ce)) return false;
  String tok = soap.substring(cs, ce);
  String user = xmlText(tok, "Username");
  String pass = xmlText(tok, "Password");
  if (user != ONVIF_USER) return false;

  int pts, pcs, pce;
  if (!findElement(tok, "Password", 0, pts, pcs, pce)) return false;
  String passTag = tok.substring(pts, pcs);
  if (passTag.indexOf("PasswordDigest") < 0) return pass == ONVIF_PASSWORD;

  String nonce64 = xmlText(tok, "Nonce");
  String created = xmlText(tok, "Created");
  uint8_t nonce[64];
  size_t nonceLen = 0;
  if (mbedtls_base64_decode(nonce, sizeof nonce, &nonceLen, (const unsigned char *)nonce64.c_str(), nonce64.length()) !=
      0) {
    return false;
  }
  size_t pwLen = strlen(ONVIF_PASSWORD);
  size_t total = nonceLen + created.length() + pwLen;
  uint8_t *buf = (uint8_t *)malloc(total);
  if (!buf) return false;
  memcpy(buf, nonce, nonceLen);
  memcpy(buf + nonceLen, created.c_str(), created.length());
  memcpy(buf + nonceLen + created.length(), ONVIF_PASSWORD, pwLen);
  uint8_t digest[20];
  mbedtls_sha1(buf, total, digest);
  free(buf);
  return base64Encode(digest, sizeof digest) == pass;
}

// Value of key=value or key="value" inside a Digest Authorization header.
static String authParam(const String &h, const char *key) {
  String k = String(key) + "=";
  int p = 0;
  while ((p = h.indexOf(k, p)) >= 0) {
    if (p > 0 && (h[p - 1] == ' ' || h[p - 1] == ',')) break;
    p += k.length();
  }
  if (p < 0) return String();
  p += k.length();
  if (p < (int)h.length() && h[p] == '"') {
    int e = h.indexOf('"', p + 1);
    return h.substring(p + 1, e < 0 ? h.length() : e);
  }
  int e = h.indexOf(',', p);
  String v = h.substring(p, e < 0 ? h.length() : e);
  v.trim();
  return v;
}

// RFC 2617 Digest (MD5), with or without qop=auth. The nonce must be one we issued.
bool digestOk(const String &header, const char *method, const char *nonce1, const char *nonce2) {
  String user = authParam(header, "username"), realm = authParam(header, "realm");
  String nonce = authParam(header, "nonce"), uri = authParam(header, "uri");
  String response = authParam(header, "response"), qop = authParam(header, "qop");
  if (user != ONVIF_USER || realm != DIGEST_REALM) return false;
  if (!((nonce1 && nonce == nonce1) || (nonce2 && nonce2[0] && nonce == nonce2))) return false;
  String ha1 = md5Hex(user + ":" + realm + ":" + ONVIF_PASSWORD);
  String ha2 = md5Hex(String(method) + ":" + uri);
  String expected;
  if (qop.length()) {
    expected = md5Hex(ha1 + ":" + nonce + ":" + authParam(header, "nc") + ":" + authParam(header, "cnonce") + ":" +
                      qop + ":" + ha2);
  } else {
    expected = md5Hex(ha1 + ":" + nonce + ":" + ha2);
  }
  response.toLowerCase();
  return expected == response;
}

bool httpBasicOk(const char *header) {
  static String expected;
  if (expected.isEmpty()) {
    String up = String(ONVIF_USER) + ":" + ONVIF_PASSWORD;
    expected = "Basic " + base64Encode((const uint8_t *)up.c_str(), up.length());
  }
  return header && expected == header;
}
