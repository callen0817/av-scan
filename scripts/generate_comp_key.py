#!/usr/bin/env python3
"""
AV Scan — Founder / Partner Permanent Complimentary Key Generator
Generates cryptographically signed AVCOMP-<ROLE>-<GRANTEE>-<8HEX> keys
recognized natively by avslam_core::licensing::LicenseManager on all platforms.

Usage:
  python scripts/generate_comp_key.py FOUNDER CHRIS
  python scripts/generate_comp_key.py PARTNER ACMECORP
"""
import hashlib
import hmac
import sys

SIGNING_CONTEXT = "AV_SCAN_ENTITLEMENT_V1_2026_ARTIFICIAL_VISION:COMP"

def generate_comp_key(role_tag: str, grantee_slug: str) -> str:
    role = "".join(c for c in role_tag.strip().upper() if c.isalnum()) or "PARTNER"
    slug = "".join(c for c in grantee_slug.strip().upper() if c.isalnum()) or "AV"
    body = f"AVCOMP-{role}-{slug}"
    sig = hmac.new(SIGNING_CONTEXT.encode("utf-8"), body.encode("utf-8"), hashlib.sha256).hexdigest()[:8].upper()
    return f"{body}-{sig}"

if __name__ == "__main__":
    role = sys.argv[1] if len(sys.argv) > 1 else "FOUNDER"
    slug = sys.argv[2] if len(sys.argv) > 2 else "CHRIS"
    print(generate_comp_key(role, slug))
