// Minimal XML helpers for SOAP requests. Not a general parser: enough to find an element by its
// local name, whatever namespace prefix the client chose.

#include "app.h"

static bool isNameChar(char c) {
  return isalnum((unsigned char)c) || c == '_' || c == '-' || c == '.';
}

bool findElement(const String &x, const char *local, int from, int &tagStart, int &contentStart, int &contentEnd) {
  const int ll = strlen(local);
  const int n = x.length();
  int p = from;
  while ((p = x.indexOf(local, p)) >= 0) {
    int q = p - 1;
    bool ok = false;
    if (q >= 0 && x[q] == '<') {
      ok = true;
    } else if (q >= 0 && x[q] == ':') {
      int r = q - 1;
      while (r >= 0 && isNameChar(x[r])) r--;
      ok = r >= 0 && r < q - 1 && x[r] == '<';
      q = r;
    }
    char after = p + ll < n ? x[p + ll] : 0;
    if (ok && (after == '>' || after == '/' || isspace((unsigned char)after))) {
      int gt = x.indexOf('>', p + ll);
      if (gt < 0) return false;
      tagStart = q;
      if (x[gt - 1] == '/') {
        contentStart = contentEnd = gt + 1;
        return true;
      }
      contentStart = gt + 1;
      int c = contentStart;
      while ((c = x.indexOf("</", c)) >= 0) {
        int gt2 = x.indexOf('>', c + 2);
        if (gt2 < 0) return false;
        String nm = x.substring(c + 2, gt2);
        nm.trim();
        int colon = nm.indexOf(':');
        if (colon >= 0) nm = nm.substring(colon + 1);
        if (nm == local) {
          contentEnd = c;
          return true;
        }
        c = gt2;
      }
      return false;
    }
    p += ll;
  }
  return false;
}

String xmlText(const String &x, const char *local) {
  int ts, cs, ce;
  if (!findElement(x, local, 0, ts, cs, ce)) return String();
  String v = x.substring(cs, ce);
  v.trim();
  return v;
}
