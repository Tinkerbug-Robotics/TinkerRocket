#pragma once

#include "OwnerGate.h"

#include <psa/crypto.h>   // the public hashing API since ESP-IDF 6.0, as TR_OTA_Receiver uses

// The SHA-256 that OwnerGate.h takes as a parameter.
namespace tr_owner
{

inline bool psaSha256(const Bytes* parts, size_t n, uint8_t out[kHashBytes])
{
    if (psa_crypto_init() != PSA_SUCCESS) return false;   // safe to repeat
    static const psa_hash_operation_t kInit = PSA_HASH_OPERATION_INIT;
    psa_hash_operation_t op = kInit;
    if (psa_hash_setup(&op, PSA_ALG_SHA_256) != PSA_SUCCESS) return false;
    bool ok = true;
    for (size_t i = 0; ok && i < n; ++i)
    {
        if (parts[i].len > 0)
            ok = psa_hash_update(&op, parts[i].data, parts[i].len) == PSA_SUCCESS;
    }
    size_t got = 0;
    if (ok) ok = psa_hash_finish(&op, out, kHashBytes, &got) == PSA_SUCCESS && got == kHashBytes;
    if (!ok) psa_hash_abort(&op);
    return ok;
}

}  // namespace tr_owner
