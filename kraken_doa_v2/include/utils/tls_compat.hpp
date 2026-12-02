#pragma once
// TLS (OpenSSL) set-up: where a TLS client finds the CA certificates it
// verifies servers against.
#include <openssl/ssl.h>

#include <string>

// Trust anchors for a TLS client context that verifies its server (the
// KrakenPro cloud web mapper, the Nominatim address search). Returns 1 on
// success like SSL_CTX_set_default_verify_paths, 0 when there are none.
// (SSL_CTX_set_default_verify_paths(ctx) - the distro's CA bundle.)
int tls_load_system_roots(SSL_CTX* ctx);
