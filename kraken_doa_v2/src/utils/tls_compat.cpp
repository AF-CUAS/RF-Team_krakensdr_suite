// See tls_compat.hpp.

#include "utils/tls_compat.hpp"

int tls_load_system_roots(SSL_CTX* ctx) { return SSL_CTX_set_default_verify_paths(ctx); }
