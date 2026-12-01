-- ============================================================================
-- AV Scan & AV SLAM Commercial Licensing Schema (Supabase / PostgreSQL)
-- Drop-in migration for the shared Artificial Vision / AV Synthesis Supabase project.
-- ============================================================================

create table if not exists public.av_scan_licenses (
    id uuid primary key default gen_random_uuid(),
    user_id uuid not null references auth.users(id) on delete cascade,
    product_key text not null unique,
    plan_id text not null check (plan_id in (
        'AV_SCAN_FREE', 'AV_SCAN_HARDWARE', 'AV_SCAN_UNIVERSAL',
        'AV_SLAM_OEM', 'AV_SCAN_HUB_BOUND', 'AV_SCAN_COMP_UNLIMITED'
    )),
    is_founders_100 boolean not null default false,
    is_permanent_comp boolean not null default false,
    is_scanhub_exempt boolean not null default false,
    comp_grant_label text,
    stripe_customer_id text,
    stripe_subscription_id text,
    status text not null default 'active' check (status in ('active', 'past_due', 'canceled', 'expired', 'revoked')),
    paid_through_utc timestamptz,
    active_host_device_id text,           -- Single active host at a time (cross-platform anti-sharing)
    active_host_platform text,
    active_lease_issued_utc timestamptz,
    active_lease_expires_utc timestamptz, -- min(issued + 24h, paid_through_utc) unless is_permanent_comp
    created_at timestamptz not null default now(),
    updated_at timestamptz not null default now()
);

create table if not exists public.av_scan_registered_hardware (
    id uuid primary key default gen_random_uuid(),
    user_id uuid not null references auth.users(id) on delete cascade,
    serial_number text not null unique,
    hardware_model text not null, -- 'AV_SCANAR_M' | 'AV_SCANAR' | 'AV_SCANAR_STEREO' | 'AV_SCANHUB' | 'AV_SCANHUB_SLIM'
    is_scanhub boolean not null default false,
    registered_at timestamptz not null default now()
);

-- Tracks distinct host devices used per calendar month (3 base + 1 per extra scanAR; scanHUB & comp exempt)
create table if not exists public.av_scan_monthly_device_pool (
    id uuid primary key default gen_random_uuid(),
    license_id uuid not null references public.av_scan_licenses(id) on delete cascade,
    year_month text not null, -- e.g. '2026-12'
    host_device_id text not null,
    platform text not null,
    first_claimed_at timestamptz not null default now(),
    last_claimed_at timestamptz not null default now(),
    unique (license_id, year_month, host_device_id)
);

-- Transactional cap of 100 Founders customers (50% promo on AV_SCAN_HARDWARE = $1,500/yr)
create table if not exists public.av_scan_founders_enrollment (
    seat_number integer primary key check (seat_number between 1 and 100),
    user_id uuid not null unique references auth.users(id) on delete cascade,
    license_id uuid not null references public.av_scan_licenses(id) on delete cascade,
    testing_agreement_signed_at timestamptz not null default now()
);

create table if not exists public.av_scan_license_audit_log (
    id bigint generated always as identity primary key,
    license_id uuid references public.av_scan_licenses(id) on delete set null,
    user_id uuid,
    event_type text not null,
    host_device_id text,
    details jsonb not null default '{}'::jsonb,
    created_at timestamptz not null default now()
);

alter table public.av_scan_licenses enable row level security;
alter table public.av_scan_registered_hardware enable row level security;
alter table public.av_scan_monthly_device_pool enable row level security;

create policy "Users view own AV Scan licenses"
    on public.av_scan_licenses for select
    using (auth.uid() = user_id);

create policy "Users view own registered AV hardware"
    on public.av_scan_registered_hardware for select
    using (auth.uid() = user_id);
