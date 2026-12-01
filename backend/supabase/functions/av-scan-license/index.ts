// ============================================================================
// AV Scan Entitlement & Single-Active-Device 24h Lease Edge Function (Supabase)
// Endpoints:
//   POST /claim       — Claims active lease on host_device_id (revokes prior host,
//                       enforces 3 + max(0, scanAR - 1) monthly devices, exempts
//                       scanHUB & permanent Founder/Partner comp grants, issues
//                       signed 24h offline lease = min(24h, paid_through_utc)).
//   POST /grant-comp  — Admin-only: issues permanent Owner or Partner comp grant.
// ============================================================================
import { createClient } from "https://esm.sh/@supabase/supabase-js@2";

const SIGNING_CONTEXT = "AV_SCAN_ENTITLEMENT_V1_2026_ARTIFICIAL_VISION";
const MAX_OFFLINE_LEASE_SEC = 24 * 3600;

async function hmacSha256Hex(key: string, msg: string): Promise<string> {
  const enc = new TextEncoder();
  const cryptoKey = await crypto.subtle.importKey(
    "raw",
    enc.encode(key),
    { name: "HMAC", hash: "SHA-256" },
    false,
    ["sign"],
  );
  const sig = await crypto.subtle.sign("HMAC", cryptoKey, enc.encode(msg));
  return Array.from(new Uint8Array(sig))
    .map((b) => b.toString(16).padStart(2, "0").toUpperCase())
    .join("");
}

function planIdToInt(planId: string): number {
  const map: Record<string, number> = {
    AV_SCAN_FREE: 0,
    AV_SCAN_HARDWARE: 1,
    AV_SCAN_UNIVERSAL: 2,
    AV_SLAM_OEM: 3,
    AV_SCAN_HUB_BOUND: 4,
    AV_SCAN_COMP_UNLIMITED: 5,
  };
  return map[planId] ?? 0;
}

Deno.serve(async (req: Request) => {
  if (req.method !== "POST") {
    return new Response(JSON.stringify({ error: "Method not allowed" }), { status: 405 });
  }

  const supabase = createClient(
    Deno.env.get("SUPABASE_URL") ?? "",
    Deno.env.get("SUPABASE_SERVICE_ROLE_KEY") ?? "",
  );

  const url = new URL(req.url);
  const body = await req.json();

  if (url.pathname.endsWith("/grant-comp")) {
    const adminSecret = req.headers.get("x-av-admin-secret");
    if (!adminSecret || adminSecret !== Deno.env.get("AV_ADMIN_SIGNING_SECRET")) {
      return new Response(JSON.stringify({ error: "Unauthorized" }), { status: 401 });
    }
    const role = String(body.role_tag ?? "PARTNER").toUpperCase().replace(/[^A-Z0-9]/g, "");
    const grantee = String(body.grantee_slug ?? "PARTNER").toUpperCase().replace(/[^A-Z0-9]/g, "");
    const keyBody = `AVCOMP-${role}-${grantee}`;
    const sig8 = (await hmacSha256Hex(`${SIGNING_CONTEXT}:COMP`, keyBody)).slice(0, 8);
    const compKey = `${keyBody}-${sig8}`;
    return new Response(JSON.stringify({ ok: true, product_key: compKey, plan_id: "AV_SCAN_COMP_UNLIMITED" }), {
      headers: { "Content-Type": "application/json" },
    });
  }

  // Default: POST /claim — Single-Active-Host 24h Lease Claim
  const { product_key, host_device_id, platform = "unknown", account_email = "" } = body;
  if (!product_key || !host_device_id) {
    return new Response(JSON.stringify({ error: "product_key and host_device_id required" }), { status: 400 });
  }

  const { data: lic, error } = await supabase
    .from("av_scan_licenses")
    .select("*")
    .eq("product_key", product_key)
    .single();

  if (error || !lic || lic.status !== "active") {
    return new Response(JSON.stringify({ error: "Active license not found" }), { status: 403 });
  }

  const nowSec = Math.floor(Date.now() / 1000);
  const paidThroughSec = lic.paid_through_utc ? Math.floor(new Date(lic.paid_through_utc).getTime() / 1000) : 0;

  if (!lic.is_permanent_comp && paidThroughSec > 0 && nowSec > paidThroughSec) {
    return new Response(JSON.stringify({ error: "Subscription expired — reverted to AV Scan Free" }), { status: 403 });
  }

  // Count registered scanAR units for +1 monthly device bonus (scanHUB & comp exempt)
  const { count: scanarCount } = await supabase
    .from("av_scan_registered_hardware")
    .select("*", { count: "exact", head: true })
    .eq("user_id", lic.user_id)
    .eq("is_scanhub", false);

  const regScanar = scanarCount ?? 0;
  const monthlyLimit = lic.is_permanent_comp || lic.is_scanhub_exempt
    ? 999
    : 3 + Math.max(0, regScanar - 1);

  const ym = new Date().toISOString().slice(0, 7); // YYYY-MM
  const { data: poolRows } = await supabase
    .from("av_scan_monthly_device_pool")
    .select("host_device_id")
    .eq("license_id", lic.id)
    .eq("year_month", ym);

  const existingHosts = new Set((poolRows ?? []).map((r: { host_device_id: string }) => r.host_device_id));
  if (!lic.is_permanent_comp && !lic.is_scanhub_exempt &&
      !existingHosts.has(host_device_id) && existingHosts.size >= monthlyLimit) {
    return new Response(JSON.stringify({
      error: `Monthly host limit reached (${existingHosts.size}/${monthlyLimit} devices used in ${ym}). Resets next month, or register an additional AV scanAR (+1 device/mo).`,
    }), { status: 403 });
  }

  // Upsert into monthly pool & transfer single-active-host lock (revoking previous host)
  await supabase.from("av_scan_monthly_device_pool").upsert({
    license_id: lic.id,
    year_month: ym,
    host_device_id,
    platform,
    last_claimed_at: new Date().toISOString(),
  }, { onConflict: "license_id,year_month,host_device_id" });

  const leaseExpiresSec = lic.is_permanent_comp
    ? 0
    : (paidThroughSec > 0 ? Math.min(nowSec + MAX_OFFLINE_LEASE_SEC, paidThroughSec) : nowSec + MAX_OFFLINE_LEASE_SEC);

  const devicesUsed = existingHosts.has(host_device_id) ? existingHosts.size : existingHosts.size + 1;

  await supabase.from("av_scan_licenses").update({
    active_host_device_id: host_device_id,
    active_host_platform: platform,
    active_lease_issued_utc: new Date(nowSec * 1000).toISOString(),
    active_lease_expires_utc: leaseExpiresSec > 0 ? new Date(leaseExpiresSec * 1000).toISOString() : null,
    updated_at: new Date().toISOString(),
  }).eq("id", lic.id);

  // Sign canonical payload matching avslam_core::licensing::LicenseManager::canonicalLeaseString()
  const canonical = [
    account_email,
    "server_claim",
    lic.product_key,
    planIdToInt(lic.plan_id),
    lic.is_founders_100 ? 1 : 0,
    lic.is_permanent_comp ? 1 : 0,
    lic.is_scanhub_exempt ? 1 : 0,
    lic.comp_grant_label ?? "",
    host_device_id,
    nowSec,
    leaseExpiresSec,
    paidThroughSec,
    regScanar,
    devicesUsed,
    monthlyLimit,
  ].join("|");

  const signature_hex = await hmacSha256Hex(SIGNING_CONTEXT, canonical);

  return new Response(JSON.stringify({
    ok: true,
    lease: {
      account_email,
      auth_provider: "server_claim",
      product_key: lic.product_key,
      plan_id: lic.plan_id,
      is_founders_100: lic.is_founders_100,
      is_permanent_comp: lic.is_permanent_comp,
      is_scanhub_exempt: lic.is_scanhub_exempt,
      comp_grant_label: lic.comp_grant_label ?? "",
      host_device_id,
      issued_utc_sec: nowSec,
      lease_expires_utc_sec: leaseExpiresSec,
      subscription_paid_through_utc_sec: paidThroughSec,
      registered_scanar_count: regScanar,
      monthly_devices_used: devicesUsed,
      monthly_devices_limit: monthlyLimit,
      signature_hex,
    },
  }), { headers: { "Content-Type": "application/json" } });
});
