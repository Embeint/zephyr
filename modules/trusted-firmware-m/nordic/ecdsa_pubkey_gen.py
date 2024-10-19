#!/usr/bin/env python3
# Copyright (c) 2024 Embeint Inc
# SPDX-License-Identifier: Apache-2.0

import argparse

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec

if __name__ == "__main__":
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--key", "-k", required=True, type=str, help="ECDSA .pem key file")
    parser.add_argument("--out", "-i", required=True, type=str, help="Output C source file")
    parser.add_argument("--name", "-n", required=True, type=str, help="Output C variable name")
    args = parser.parse_args()

    # Load the private key
    with open(args.key, "rb") as f:
        private_key = serialization.load_pem_private_key(f.read(), password=None)
    public_key = private_key.public_key()

    # MCUboot validates the public key embedded in each image against a hash of the
    # DER encoded SubjectPublicKeyInfo (RFC5480) stored in the BL2 ROTPK OTP slots.
    if isinstance(public_key.curve, ec.SECP256R1):
        digest = hashes.Hash(hashes.SHA256())
    elif isinstance(public_key.curve, ec.SECP384R1):
        digest = hashes.Hash(hashes.SHA384())
    else:
        raise ValueError("Unsupported elliptic curve")

    digest.update(
        public_key.public_bytes(
            encoding=serialization.Encoding.DER,
            format=serialization.PublicFormat.SubjectPublicKeyInfo,
        )
    )
    raw_key = digest.finalize()

    with open(args.out, "w", encoding="utf-8") as f:
        f.write(f"/* Public key hash generated from {args.key}, DO NOT EDIT */\n")
        f.write(f"static const uint8_t {args.name}[] = {{\n")
        for i in range(0, len(raw_key), 8):
            chunk = raw_key[i : i + 8]
            f.write("\t" + ", ".join(f"0x{b:02x}" for b in chunk) + ",\n")
        f.write("};\n")
