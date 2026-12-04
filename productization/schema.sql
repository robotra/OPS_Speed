-- Street Ops: backing database sketch (PostgreSQL 16+)
-- Companion to software-sketch.md. Loads cleanly into an empty database; not yet a migration.
-- Load it as the role that will own the tables (it needs CREATEROLE and BYPASSRLS to create
-- street_app and street_ops, but not superuser, so a managed database's admin role works).
--
-- Sections
--   1. Hardware and manufacturing    units, unit_events, factory_tests, labels
--   2. Customers and access          organizations, users, memberships, invitations, api_keys
--   3. Sales and shipping            orders, order_units, shipments
--   4. Onboarding                    claims, transfers, sites, deployments
--   5. Survey data                   raw_events, reports, vehicles, hourly_rollups (partitioned by month)
--   6. Dashboards and embedding      dashboards, embed_tokens
--   7. Billing                       plans, subscriptions, billing_periods, billing_lines, stripe_events
--   8. Tenant isolation              row-level security policies
--
-- Conventions: ids are UUIDs (gen_random_uuid, built in since PG 13); times are timestamptz;
-- every customer-owned row carries org_id so row-level security can filter it.

BEGIN;

-- ============================================================================
-- 1. Hardware and manufacturing
-- ============================================================================

-- Life of one physical unit, from parts received to retirement.
CREATE TYPE unit_state AS ENUM (
    'registered',   -- step 1: imported into the Particle product at receiving
    'assembled',    -- step 2: built into the enclosure at the build station
    'tested',       -- step 2: factory test passed (radar self-test + cloud publish)
    'labeled',      -- step 2: claim code assigned, QR label printed (only after a pass)
    'in_stock',     -- SIM deactivated, charged to storage level, on the shelf
    'shipped',      -- step 3: allocated to an order and shipped
    'active',       -- step 4: claimed by the organization, SIM live
    'suspended',    -- unpaid: SIM deactivated, data read-only
    'rma',          -- returned for repair
    'retired'
);

CREATE TABLE units (
    id                 uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    serial             text UNIQUE,                       -- our serial, printed on the label: SO-2700123.
                                                          -- Assigned with the claim code after a test pass
                                                          -- (step 2), so NULL while registered/assembled/tested
    particle_device_id text NOT NULL UNIQUE,              -- 24 hex chars; "coreid" in events
    particle_serial    text NOT NULL UNIQUE,              -- from the Boron's data-matrix sticker
    iccid              text UNIQUE,                       -- SIM, for activate/deactivate calls
    platform           text NOT NULL DEFAULT 'boron',     -- boron | msom
    particle_product_id integer NOT NULL,
    hw_revision        text,
    claim_code         text UNIQUE,                       -- 12 random Crockford base32 chars, in the customer QR
    state              unit_state NOT NULL DEFAULT 'registered',
    org_id             uuid,                              -- owner once claimed (FK added below)
    service_paid_until date,                              -- included year: from activation, or delivery + 60 days if sooner
    firmware_version   text,
    last_seen_at       timestamptz,
    last_battery_pct   smallint,
    last_pack_mv       integer,
    notes              text,
    created_at         timestamptz NOT NULL DEFAULT now(),
    updated_at         timestamptz NOT NULL DEFAULT now(),
    -- Crockford base32 (no I, L, O, U: easy to read off a label and type), 60 bits.
    CHECK (claim_code IS NULL OR claim_code ~ '^[0-9A-HJKMNP-TV-Z]{12}$'),
    -- Every unit that got a label has a serial. rma and retired are left out because a unit
    -- that fails its factory test can be scrapped without ever being labeled.
    CONSTRAINT units_serial_after_label
        CHECK (serial IS NOT NULL OR state NOT IN ('labeled', 'in_stock', 'shipped', 'active', 'suspended'))
);
CREATE INDEX units_org ON units (org_id) WHERE org_id IS NOT NULL;
CREATE INDEX units_state ON units (state);

-- Append-only audit trail: every state change, SIM action, claim, transfer, support action.
CREATE TABLE unit_events (
    id         bigserial PRIMARY KEY,
    unit_id    uuid NOT NULL REFERENCES units (id),
    kind       text NOT NULL,          -- state_change | sim_activate | sim_deactivate | claim | transfer | note ...
    from_state unit_state,
    to_state   unit_state,
    actor      text NOT NULL,          -- 'staff:<user id>', 'customer:<user id>', 'system:<job>'
    data       jsonb NOT NULL DEFAULT '{}',
    at         timestamptz NOT NULL DEFAULT now()
);
CREATE INDEX unit_events_unit ON unit_events (unit_id, at);

CREATE TABLE factory_tests (
    id          bigserial PRIMARY KEY,
    unit_id     uuid NOT NULL REFERENCES units (id),
    started_at  timestamptz NOT NULL DEFAULT now(),
    finished_at timestamptz,
    passed      boolean,
    -- e.g. {"radar_version":"1.2.6","radar_lines":true,"publish_ok":true,"rssi":-85,"battery_pct":96}
    results     jsonb NOT NULL DEFAULT '{}',
    operator    text
);

CREATE TABLE labels (
    id         bigserial PRIMARY KEY,
    unit_id    uuid NOT NULL REFERENCES units (id),
    claim_code text NOT NULL,              -- a reprint after RMA gets a new code
    format     text NOT NULL DEFAULT 'qr-50mm',
    printed_at timestamptz NOT NULL DEFAULT now(),
    printed_by text
);

-- ============================================================================
-- 2. Customers and access
-- ============================================================================

CREATE TABLE organizations (
    id                 uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    name               text NOT NULL,
    slug               text NOT NULL UNIQUE,         -- used in dashboard URLs
    billing_email      text,
    stripe_customer_id text UNIQUE,
    timezone           text NOT NULL DEFAULT 'America/New_York',
    units_of_speed     text NOT NULL DEFAULT 'mph' CHECK (units_of_speed IN ('mph', 'kmh')),
    created_at         timestamptz NOT NULL DEFAULT now()
);
ALTER TABLE units ADD CONSTRAINT units_org_fk FOREIGN KEY (org_id) REFERENCES organizations (id);

-- Identity lives in Cognito; this row links its subject to our data.
CREATE TABLE users (
    id          uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    cognito_sub text NOT NULL UNIQUE,
    email       text NOT NULL UNIQUE,
    name        text,
    is_staff    boolean NOT NULL DEFAULT false,      -- Street Ops staff: factory and support tools
    created_at  timestamptz NOT NULL DEFAULT now()
);

CREATE TYPE member_role AS ENUM ('admin', 'member', 'viewer');

CREATE TABLE memberships (
    org_id     uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    user_id    uuid NOT NULL REFERENCES users (id) ON DELETE CASCADE,
    role       member_role NOT NULL DEFAULT 'member',
    created_at timestamptz NOT NULL DEFAULT now(),
    PRIMARY KEY (org_id, user_id)
);

CREATE TABLE invitations (
    id          uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id      uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    email       text NOT NULL,
    role        member_role NOT NULL DEFAULT 'member',
    token_hash  bytea NOT NULL UNIQUE,               -- sha256 of the emailed token
    invited_by  uuid REFERENCES users (id),
    expires_at  timestamptz NOT NULL,
    accepted_at timestamptz
);

-- Customer API keys: shown once, stored hashed. Prefix lets support identify a key safely.
CREATE TABLE api_keys (
    id           uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id       uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    name         text NOT NULL,
    prefix       text NOT NULL,                      -- first 12 chars: "so_live_" + 4 random, e.g. "so_live_3fK9"
    key_hash     bytea NOT NULL UNIQUE,              -- sha256 of the full key
    scopes       text[] NOT NULL DEFAULT '{read:data}',
    created_by   uuid REFERENCES users (id),
    created_at   timestamptz NOT NULL DEFAULT now(),
    last_used_at timestamptz,
    revoked_at   timestamptz
);
-- Not unique: 4 random characters can repeat across keys. Lookups match prefix and hash.
CREATE INDEX api_keys_prefix ON api_keys (prefix);

-- ============================================================================
-- 3. Sales and shipping
-- ============================================================================

CREATE TYPE order_status AS ENUM ('quote', 'paid', 'allocated', 'shipped', 'delivered', 'cancelled');

CREATE TABLE orders (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    number          text NOT NULL UNIQUE,            -- SO-ORD-000123
    org_id          uuid REFERENCES organizations (id), -- may be unknown until the customer signs up
    customer_name   text NOT NULL,
    customer_email  text NOT NULL,
    ship_to         jsonb NOT NULL,                  -- address
    quantity        integer NOT NULL CHECK (quantity > 0),
    status          order_status NOT NULL DEFAULT 'paid',
    stripe_payment  text,                            -- checkout session / invoice id
    po_number       text,
    created_at      timestamptz NOT NULL DEFAULT now()
);

-- Which units filled which order. When the customer claims a unit from their order, the
-- claim flow can pre-select the organization and skip the presence check if policy allows.
CREATE TABLE order_units (
    order_id uuid NOT NULL REFERENCES orders (id),
    unit_id  uuid NOT NULL UNIQUE REFERENCES units (id),
    PRIMARY KEY (order_id, unit_id)
);

CREATE TABLE shipments (
    id           uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    order_id     uuid NOT NULL REFERENCES orders (id),
    carrier      text,
    tracking     text,
    shipped_at   timestamptz,
    delivered_at timestamptz
);

-- ============================================================================
-- 4. Onboarding: claims, transfers, sites, deployments
-- ============================================================================

CREATE TYPE claim_status AS ENUM ('awaiting_presence', 'complete', 'expired', 'rejected');

-- One row per claim attempt (customer scanned the QR and signed in).
CREATE TABLE claims (
    id                 uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    unit_id            uuid NOT NULL REFERENCES units (id),
    org_id             uuid NOT NULL REFERENCES organizations (id),
    user_id            uuid NOT NULL REFERENCES users (id),
    status             claim_status NOT NULL DEFAULT 'awaiting_presence',
    transfer_id        uuid,                         -- set when claiming an owned unit by transfer
    presence_deadline  timestamptz NOT NULL,         -- magnet tap must arrive before this
    presence_event_at  timestamptz,
    created_at         timestamptz NOT NULL DEFAULT now(),
    completed_at       timestamptz
);
-- At most one live claim per unit.
CREATE UNIQUE INDEX claims_one_open ON claims (unit_id) WHERE status = 'awaiting_presence';

CREATE TABLE transfers (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    unit_id         uuid NOT NULL REFERENCES units (id),
    from_org_id     uuid NOT NULL REFERENCES organizations (id),
    code_hash       bytea NOT NULL,                  -- one-time transfer code, shown once
    include_history boolean NOT NULL DEFAULT false,
    created_by      uuid NOT NULL REFERENCES users (id),
    expires_at      timestamptz NOT NULL,
    completed_at    timestamptz,
    to_org_id       uuid REFERENCES organizations (id)
);
ALTER TABLE claims ADD CONSTRAINT claims_transfer_fk FOREIGN KEY (transfer_id) REFERENCES transfers (id);

-- A place where a unit is mounted. Survives unit swaps.
CREATE TABLE sites (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id          uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    name            text NOT NULL,                   -- "Kelly Dr at Fountain Green"
    road            text,
    lat             double precision,
    lon             double precision,
    speed_limit     smallint,
    dir_in_name     text NOT NULL DEFAULT 'Towards',  -- e.g. "Northbound"
    dir_out_name    text NOT NULL DEFAULT 'Away',
    tags            text[] NOT NULL DEFAULT '{}',
    created_at      timestamptz NOT NULL DEFAULT now(),
    archived_at     timestamptz,
    UNIQUE (id, org_id)                              -- target of same-org foreign keys below
);
CREATE INDEX sites_org ON sites (org_id);

-- A unit at a site for a period. The ingest worker attributes each report to the unit's
-- deployment with ended_at IS NULL whose org_id is the unit's current owner, so a site's
-- history never mixes units or owners. Customers can't write started_at or ended_at: a
-- deployment starts when it is inserted and ends through end_deployment() or an owner change
-- (section 8), so it can't be backdated or held open with a future ended_at.
CREATE TABLE deployments (
    id               uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id           uuid NOT NULL REFERENCES organizations (id),
    site_id          uuid NOT NULL,
    unit_id          uuid NOT NULL REFERENCES units (id),
    beam_angle_deg   real NOT NULL DEFAULT 0,        -- for cosine correction in the cloud
    mount_height_m   real,
    lane_offset_m    real,
    invert_direction boolean NOT NULL DEFAULT false,
    started_at       timestamptz NOT NULL DEFAULT now(),
    ended_at         timestamptz,
    CHECK (ended_at IS NULL OR ended_at > started_at),
    UNIQUE (id, org_id),                             -- target of same-org foreign keys below
    -- The site must belong to the same organization as the deployment.
    FOREIGN KEY (site_id, org_id) REFERENCES sites (id, org_id)
);
-- One open deployment per unit.
CREATE UNIQUE INDEX deployments_one_open ON deployments (unit_id) WHERE ended_at IS NULL;
CREATE INDEX deployments_site ON deployments (site_id, started_at);

-- The unit must also belong to the deployment's organization. This can't be a composite
-- foreign key: units.org_id is NULL while a unit is in stock and changes on a transfer, and
-- closed deployments keep pointing at the unit under its old owner. So a trigger checks it
-- whenever a deployment is created, moved to another unit or org, or reopened. It runs for
-- every role, staff and ingest included. An in-stock unit (org_id NULL) never matches.
-- The trigger runs as the table owner so it can lock the unit row (FOR SHARE needs UPDATE on
-- units, which street_app doesn't have); the tenant policy's WITH CHECK still forces
-- NEW.org_id = current_org(), so a tenant can only attach its own units.
--
-- The lock matters: an owner change (claim, transfer, release) has to wait for any
-- uncommitted deployment insert on that unit, and an insert that waits for an owner change
-- is rechecked against the new owner. A second trigger on units then refuses to change the
-- owner while the unit has an open deployment, so the deployment must be closed first.
-- Owner changes (claim_complete in section 8, and staff releases) run at READ COMMITTED (the
-- default) in this order:
--     SELECT ... FROM units WHERE id = ? FOR UPDATE;
--     UPDATE deployments SET ended_at = now() WHERE unit_id = ? AND ended_at IS NULL;
--     UPDATE units SET org_id = ... WHERE id = ?;
CREATE FUNCTION deployments_check_unit_owner() RETURNS trigger
LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
BEGIN
    IF TG_OP = 'INSERT'
       OR NEW.unit_id IS DISTINCT FROM OLD.unit_id
       OR NEW.org_id IS DISTINCT FROM OLD.org_id
       OR (NEW.ended_at IS NULL AND OLD.ended_at IS NOT NULL) THEN
        PERFORM 1 FROM units u WHERE u.id = NEW.unit_id AND u.org_id = NEW.org_id FOR SHARE;
        IF NOT FOUND THEN
            RAISE EXCEPTION 'unit % is not owned by organization %', NEW.unit_id, NEW.org_id
                USING ERRCODE = 'foreign_key_violation';
        END IF;
    END IF;
    RETURN NEW;
END $$;
CREATE TRIGGER deployments_unit_owner BEFORE INSERT OR UPDATE ON deployments
    FOR EACH ROW EXECUTE FUNCTION deployments_check_unit_owner();

CREATE FUNCTION units_check_open_deployment() RETURNS trigger
LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
BEGIN
    IF EXISTS (SELECT 1 FROM deployments d WHERE d.unit_id = NEW.id AND d.ended_at IS NULL) THEN
        RAISE EXCEPTION 'unit % has an open deployment; close it before changing the owner', NEW.id
            USING ERRCODE = 'foreign_key_violation';
    END IF;
    RETURN NEW;
END $$;
CREATE TRIGGER units_owner_change BEFORE UPDATE OF org_id ON units
    FOR EACH ROW WHEN (NEW.org_id IS DISTINCT FROM OLD.org_id)
    EXECUTE FUNCTION units_check_open_deployment();

-- ============================================================================
-- 5. Survey data (partitioned by month; drop old partitions for retention)
-- ============================================================================

-- Every event exactly as received, for replay if parsing changes. Kept ~90 days, then S3.
CREATE TABLE raw_events (
    particle_device_id text NOT NULL,
    published_at       timestamptz NOT NULL,
    event_name         text NOT NULL,
    body               jsonb NOT NULL,
    received_at        timestamptz NOT NULL DEFAULT now(),
    source             text NOT NULL,                -- sqs | webhook | stream
    PRIMARY KEY (particle_device_id, published_at, event_name)
) PARTITION BY RANGE (published_at);

-- One row per speed_survey event (one listening window). Same fields as api/ today.
CREATE TABLE reports (
    unit_id        uuid NOT NULL REFERENCES units (id),
    published_at   timestamptz NOT NULL,
    org_id         uuid REFERENCES organizations (id),    -- NULL for factory-test data
    deployment_id  uuid,
    site_id        uuid,
    start_at       timestamptz NOT NULL,
    listen_s       integer NOT NULL,
    clock_set      boolean NOT NULL,
    mode           text NOT NULL CHECK (mode IN ('normal', 'low')),
    battery_pct    smallint,
    pack_mv        integer,
    rejected       integer NOT NULL DEFAULT 0,
    in_n  integer NOT NULL, in_p50  smallint, in_p85  smallint, in_max  smallint, in_hist  smallint[],
    out_n integer NOT NULL, out_p50 smallint, out_p85 smallint, out_max smallint, out_hist smallint[],
    has_vehicles   boolean NOT NULL DEFAULT false,
    received_at    timestamptz NOT NULL DEFAULT now(),
    PRIMARY KEY (unit_id, published_at),                  -- dedup key: re-sent events are ignored
    -- Deployment and site must belong to the report's organization. Factory-test rows have
    -- all three NULL, and a NULL column skips the check (MATCH SIMPLE).
    FOREIGN KEY (deployment_id, org_id) REFERENCES deployments (id, org_id),
    FOREIGN KEY (site_id, org_id) REFERENCES sites (id, org_id)
) PARTITION BY RANGE (published_at);
CREATE INDEX reports_site_time ON reports (site_id, start_at);
CREATE INDEX reports_org_time ON reports (org_id, start_at);

-- Individual vehicles, from events that listed them (light traffic).
CREATE TABLE vehicles (
    unit_id       uuid NOT NULL,
    published_at  timestamptz NOT NULL,              -- the report it came in
    seq           smallint NOT NULL,                 -- position in the event's list
    org_id        uuid,
    site_id       uuid,
    seen_at       timestamptz NOT NULL,
    mph_raw       smallint NOT NULL,                 -- signed, as the radar measured it
    mph           smallint NOT NULL,                 -- unsigned, cosine-corrected for the deployment
    direction     text NOT NULL CHECK (direction IN ('in', 'out')),
    PRIMARY KEY (unit_id, published_at, seq),
    FOREIGN KEY (unit_id, published_at) REFERENCES reports (unit_id, published_at) ON DELETE CASCADE
) PARTITION BY RANGE (published_at);
CREATE INDEX vehicles_site_time ON vehicles (site_id, seen_at);

-- Hourly per-site rollups, kept for the life of the account. Rebuilt by a job from reports.
CREATE TABLE hourly_rollups (
    site_id     uuid NOT NULL,
    org_id      uuid NOT NULL REFERENCES organizations (id),
    hour        timestamptz NOT NULL,
    direction   text NOT NULL CHECK (direction IN ('in', 'out')),
    reports     smallint NOT NULL,
    listen_s    integer NOT NULL,
    n           integer NOT NULL,
    p50         smallint,
    p85         smallint,
    max         smallint,
    hist        integer[] NOT NULL,                  -- 17 x 5-mph bands
    exact       boolean NOT NULL,                    -- percentiles from individual vehicles
    PRIMARY KEY (site_id, hour, direction),
    FOREIGN KEY (site_id, org_id) REFERENCES sites (id, org_id)
);

-- Partitions: a monthly job creates next month's in advance. Two months shown.
CREATE TABLE raw_events_2026_12 PARTITION OF raw_events FOR VALUES FROM ('2026-12-01') TO ('2027-01-01');
CREATE TABLE raw_events_2027_01 PARTITION OF raw_events FOR VALUES FROM ('2027-01-01') TO ('2027-02-01');
CREATE TABLE reports_2026_12    PARTITION OF reports    FOR VALUES FROM ('2026-12-01') TO ('2027-01-01');
CREATE TABLE reports_2027_01    PARTITION OF reports    FOR VALUES FROM ('2027-01-01') TO ('2027-02-01');
CREATE TABLE vehicles_2026_12   PARTITION OF vehicles   FOR VALUES FROM ('2026-12-01') TO ('2027-01-01');
CREATE TABLE vehicles_2027_01   PARTITION OF vehicles   FOR VALUES FROM ('2027-01-01') TO ('2027-02-01');

-- Retention (checked on PostgreSQL 17). Archive the month to S3 first, then:
--
--   DROP TABLE raw_events_2026_12;                          -- no foreign keys: plain drop
--   DROP TABLE vehicles_2026_12;                            -- vehicles always go first
--   ALTER TABLE reports DETACH PARTITION reports_2026_12;   -- then reports: detach ...
--   DROP TABLE reports_2026_12;                             -- ... and drop
--
-- The vehicles -> reports foreign key stays. Because of it, a plain DROP TABLE on a reports
-- partition fails ("other objects depend on it"), and DETACH fails while vehicles rows for
-- that month still exist. Vehicles are kept 13 months and reports 3 years, so the vehicles
-- partition is always gone by then. Never use DROP ... CASCADE on a reports partition: it
-- drops the vehicles -> reports foreign key for every partition, not just that month's.
-- Run the partition and retention jobs as the role that owns these tables (the one that
-- loaded this file): only the owner can create, detach or drop partitions, and the default
-- privileges in section 8 apply to tables that role creates.

-- ============================================================================
-- 6. Dashboards and embedding
-- ============================================================================

-- A customer-built dashboard: layout and widgets are JSON so the front end can evolve
-- without migrations. Example config:
--   {"theme":{"accent":"#d62728","logo_url":"..."},
--    "widgets":[{"type":"kpi","metric":"p85","site_ids":["..."],"range":"-7d"},
--               {"type":"hourly_volume","site_ids":["..."],"range":"-24h","split":"direction"},
--               {"type":"histogram","site_ids":["..."],"range":"-30d"},
--               {"type":"map","site_ids":"all"}]}
CREATE TABLE dashboards (
    id          uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id      uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    name        text NOT NULL,
    config      jsonb NOT NULL DEFAULT '{"widgets":[]}',
    is_default  boolean NOT NULL DEFAULT false,
    created_by  uuid REFERENCES users (id),
    updated_at  timestamptz NOT NULL DEFAULT now(),
    UNIQUE (id, org_id)                              -- target of the embed_tokens foreign key
);
-- config.site_ids can't be a foreign key. The dashboard and embed code reads sites through
-- street_app with app.org_id set, so an id from another organization returns no rows.

-- Lets a dashboard be embedded in the customer's own site (iframe or <script> widget) or
-- shared by link, read-only, without a login. Limited to the dashboard's sites.
CREATE TABLE embed_tokens (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id          uuid NOT NULL REFERENCES organizations (id) ON DELETE CASCADE,
    dashboard_id    uuid NOT NULL,
    -- In the embed URL. It is a bearer secret: with allowed_origins empty (link sharing) anyone
    -- who has it can view the dashboard, and the Origin check only stops other sites framing it,
    -- not a script fetching the data. So it is at least 128 random bits, base64url encoded.
    public_id       text NOT NULL UNIQUE CHECK (public_id ~ '^[A-Za-z0-9_-]{22,}$'),
    allowed_origins text[] NOT NULL DEFAULT '{}',    -- frame-ancestors / CORS; empty = link sharing only
    hide_vehicle_detail boolean NOT NULL DEFAULT true,
    created_by      uuid REFERENCES users (id),
    created_at      timestamptz NOT NULL DEFAULT now(),
    expires_at      timestamptz,
    revoked_at      timestamptz,
    -- The dashboard must belong to the token's organization.
    FOREIGN KEY (dashboard_id, org_id) REFERENCES dashboards (id, org_id) ON DELETE CASCADE
);

-- ============================================================================
-- 7. Billing (Stripe is the source of truth for money; these tables mirror and explain it)
-- ============================================================================

CREATE TABLE plans (
    code                 text PRIMARY KEY,           -- 'standard', 'municipal-annual'
    name                 text NOT NULL,
    price_per_unit_month numeric(8,2) NOT NULL,      -- e.g. 20.00
    stripe_price_id      text NOT NULL,
    data_retention_days  integer,                    -- NULL = life of account
    max_api_calls_day    integer,
    active               boolean NOT NULL DEFAULT true
);

CREATE TYPE subscription_status AS ENUM ('trialing', 'active', 'past_due', 'suspended', 'cancelled');

CREATE TABLE subscriptions (
    id                     uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id                 uuid NOT NULL UNIQUE REFERENCES organizations (id),
    plan_code              text NOT NULL REFERENCES plans (code),
    stripe_subscription_id text UNIQUE,
    status                 subscription_status NOT NULL DEFAULT 'active',
    billing_anchor_day     smallint NOT NULL DEFAULT 1,
    current_period_start   date,
    current_period_end     date,
    grace_until            date,                     -- past_due -> suspended after this
    created_at             timestamptz NOT NULL DEFAULT now()
);

-- One row per org per month: what was billed and why. Written by the monthly billing job
-- before it reports usage to Stripe, so every invoice line can be explained.
CREATE TABLE billing_periods (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    org_id          uuid NOT NULL REFERENCES organizations (id),
    period_start    date NOT NULL,
    period_end      date NOT NULL,
    billable_units  integer NOT NULL,
    amount          numeric(10,2) NOT NULL,
    stripe_invoice_id text UNIQUE,
    status          text NOT NULL DEFAULT 'draft',   -- draft | reported | invoiced | paid | failed
    created_at      timestamptz NOT NULL DEFAULT now(),
    UNIQUE (org_id, period_start)
);

CREATE TABLE billing_lines (
    billing_period_id uuid NOT NULL REFERENCES billing_periods (id) ON DELETE CASCADE,
    unit_id           uuid NOT NULL REFERENCES units (id),
    days_active       smallint NOT NULL,
    included          boolean NOT NULL,              -- covered by service_paid_until (first year)
    amount            numeric(8,2) NOT NULL,
    PRIMARY KEY (billing_period_id, unit_id)
);

-- Stripe webhooks, stored before processing: makes handling idempotent and replayable.
CREATE TABLE stripe_events (
    id           text PRIMARY KEY,                   -- evt_...
    type         text NOT NULL,
    payload      jsonb NOT NULL,
    received_at  timestamptz NOT NULL DEFAULT now(),
    processed_at timestamptz,
    error        text
);

-- Units a given org pays for this month: active, past their included service.
CREATE VIEW billable_units AS
SELECT u.org_id, u.id AS unit_id, u.serial, u.service_paid_until
FROM units u
WHERE u.state = 'active'
  AND (u.service_paid_until IS NULL OR u.service_paid_until < date_trunc('month', now())::date);

-- ============================================================================
-- 8. Tenant isolation: row-level security
-- ============================================================================
-- The API connects as role street_app. Each request's transaction first resolves who is
-- calling, through the SECURITY DEFINER functions below (street_app can't read api_keys,
-- embed_tokens or invitations before app.org_id is set), then runs
--     SET LOCAL app.user_id = '<uuid>'   -- signed-in user (from resolve_user); not set for API keys and embeds
--     SET LOCAL app.org_id  = '<uuid>'   -- the organization, once the user is checked as a member
-- Staff tools and background jobs connect as street_ops, which bypasses RLS. The ingest worker
-- uses street_ops too, because it writes rows for every organization. The partition and
-- retention jobs are the exception: they connect as the role that owns the tables (section 5).
-- The request path never connects as street_ops. Customer actions that cross organizations or
-- touch columns street_app can't see (claims, transfers, ending a deployment, the Stripe
-- customer id) go through the SECURITY DEFINER functions at the end of this section.

DO $$ BEGIN
    CREATE ROLE street_app NOLOGIN;
EXCEPTION WHEN duplicate_object THEN NULL; END $$;
DO $$ BEGIN
    CREATE ROLE street_ops NOLOGIN BYPASSRLS;
EXCEPTION WHEN duplicate_object THEN NULL; END $$;

CREATE FUNCTION current_org() RETURNS uuid LANGUAGE sql STABLE AS
$$ SELECT nullif(current_setting('app.org_id', true), '')::uuid $$;
CREATE FUNCTION current_app_user() RETURNS uuid LANGUAGE sql STABLE AS
$$ SELECT nullif(current_setting('app.user_id', true), '')::uuid $$;

GRANT USAGE ON SCHEMA public TO street_app, street_ops;

-- street_ops: BYPASSRLS only skips policies; it still needs privileges. The default
-- privileges cover tables and partitions created later by the role running this file, so the
-- partition job must run as that role (see section 5).
GRANT SELECT, INSERT, UPDATE, DELETE ON ALL TABLES IN SCHEMA public TO street_ops;
GRANT USAGE, SELECT ON ALL SEQUENCES IN SCHEMA public TO street_ops;
ALTER DEFAULT PRIVILEGES IN SCHEMA public GRANT SELECT, INSERT, UPDATE, DELETE ON TABLES TO street_ops;
ALTER DEFAULT PRIVILEGES IN SCHEMA public GRANT USAGE, SELECT ON SEQUENCES TO street_ops;

-- Org-scoped tables. The customer app writes the first group. Survey data is written only by
-- the ingest worker and jobs, and billing only by the billing job and Stripe webhooks (all as
-- street_ops), so customers get read-only access to the second group.
DO $$
DECLARE t text;
BEGIN
    FOREACH t IN ARRAY ARRAY['sites', 'deployments', 'dashboards', 'embed_tokens', 'api_keys',
                             'memberships', 'invitations', 'claims',
                             'reports', 'vehicles', 'hourly_rollups',
                             'billing_periods', 'subscriptions'] LOOP
        EXECUTE format('ALTER TABLE %I ENABLE ROW LEVEL SECURITY', t);
        EXECUTE format('CREATE POLICY tenant ON %I USING (org_id = current_org()) WITH CHECK (org_id = current_org())', t);
    END LOOP;
END $$;
GRANT SELECT, INSERT, UPDATE, DELETE
    ON sites, dashboards, embed_tokens, api_keys, memberships, invitations TO street_app;
GRANT SELECT ON reports, vehicles, hourly_rollups, billing_periods, subscriptions TO street_app;
-- Claims are read-only for the app (polling a claim's status); they change only through
-- claim_start, transfer_accept and claim_complete below.
GRANT SELECT ON claims TO street_app;

-- Deployments: customers choose the unit, site and mounting details, but not the dates.
-- INSERT leaves started_at and ended_at to their defaults (now() and NULL), and UPDATE can
-- change only the descriptive columns. A deployment is ended with end_deployment(id), and
-- the unit and owner can't be changed afterwards (close it and create a new one instead).
GRANT SELECT, DELETE ON deployments TO street_app;
GRANT INSERT (id, org_id, site_id, unit_id, beam_angle_deg, mount_height_m, lane_offset_m, invert_direction)
    ON deployments TO street_app;
GRANT UPDATE (site_id, beam_angle_deg, mount_height_m, lane_offset_m, invert_direction)
    ON deployments TO street_app;

-- A signed-in user also sees their own memberships in every organization (the org picker,
-- and the membership check before app.org_id is set).
CREATE POLICY self_read ON memberships FOR SELECT USING (user_id = current_app_user());

-- Users: yourself, and the members of the current organization.
ALTER TABLE users ENABLE ROW LEVEL SECURITY;
CREATE POLICY self_and_members ON users FOR SELECT USING (
    id = current_app_user()
    OR id IN (SELECT m.user_id FROM memberships m WHERE m.org_id = current_org()));
GRANT SELECT ON users TO street_app;

-- Organizations: the current one, plus the ones the signed-in user belongs to. billing_email
-- and stripe_customer_id are left out of the grant (billing details come from Stripe's
-- portal), so the app must name its columns rather than SELECT *.
ALTER TABLE organizations ENABLE ROW LEVEL SECURITY;
CREATE POLICY tenant_read ON organizations FOR SELECT USING (
    id = current_org()
    OR id IN (SELECT m.org_id FROM memberships m WHERE m.user_id = current_app_user()));
GRANT SELECT (id, name, slug, timezone, units_of_speed, created_at) ON organizations TO street_app;
-- Settings page: the current organization only. The slug (in URLs) and billing columns stay
-- with staff and the Stripe webhooks. The API checks the user is an admin before the update.
CREATE POLICY tenant_update ON organizations FOR UPDATE
    USING (id = current_org()) WITH CHECK (id = current_org());
GRANT UPDATE (name, timezone, units_of_speed) ON organizations TO street_app;

-- Units: customers see only their own, read-only (claims and transfers go through the
-- functions below).
ALTER TABLE units ENABLE ROW LEVEL SECURITY;
CREATE POLICY tenant_read ON units FOR SELECT USING (org_id = current_org());
GRANT SELECT ON units, plans TO street_app;

-- Resolution functions. They are SECURITY DEFINER (search_path pinned) and owned by the role
-- that loads this file. That role owns the tables and RLS isn't FORCEd on them, so the
-- functions read past the tenant policies. They return only what the request needs to set
-- app.user_id / app.org_id; street_app is the only role allowed to call them.

-- Cognito subject -> users.id, creating the row on first sign-in. Call only with the subject
-- and email from a verified Cognito token. Returns NULL if the email already belongs to a
-- different Cognito subject (account re-created, another user pool or identity provider): the
-- API shows "this email is linked to another sign-in, contact support", and staff relink the
-- row after checking. It never relinks by email on its own, so an unverified email at another
-- provider can't take over an account.
CREATE FUNCTION resolve_user(p_cognito_sub text, p_email text, p_name text DEFAULT NULL)
RETURNS uuid LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE v_id uuid;
BEGIN
    SELECT u.id INTO v_id FROM users u WHERE u.cognito_sub = p_cognito_sub;
    IF v_id IS NULL THEN
        INSERT INTO users (cognito_sub, email, name) VALUES (p_cognito_sub, p_email, p_name)
        ON CONFLICT DO NOTHING            -- cognito_sub or email already taken
        RETURNING id INTO v_id;
        IF v_id IS NULL THEN   -- lost a race with a parallel first sign-in, or the email is taken
            SELECT u.id INTO v_id FROM users u WHERE u.cognito_sub = p_cognito_sub;
        END IF;
    END IF;
    RETURN v_id;
END $$;

-- X-API-Key: the API hashes the presented key; no row means reject.
CREATE FUNCTION resolve_api_key(p_prefix text, p_key_hash bytea)
RETURNS TABLE (org_id uuid, api_key_id uuid, scopes text[])
LANGUAGE sql STABLE SECURITY DEFINER SET search_path = public, pg_temp AS $$
    SELECT k.org_id, k.id, k.scopes
    FROM api_keys k
    WHERE k.prefix = p_prefix AND k.key_hash = p_key_hash AND k.revoked_at IS NULL
$$;

-- Embeds: public_id from the URL; the API still checks the Origin against allowed_origins.
CREATE FUNCTION resolve_embed(p_public_id text)
RETURNS TABLE (org_id uuid, embed_token_id uuid, dashboard_id uuid,
               allowed_origins text[], hide_vehicle_detail boolean)
LANGUAGE sql STABLE SECURITY DEFINER SET search_path = public, pg_temp AS $$
    SELECT e.org_id, e.id, e.dashboard_id, e.allowed_origins, e.hide_vehicle_detail
    FROM embed_tokens e
    WHERE e.public_id = p_public_id
      AND e.revoked_at IS NULL
      AND (e.expires_at IS NULL OR e.expires_at > now())
$$;

-- Invitation acceptance by the signed-in user (app.user_id must be set). Adds the membership
-- and returns the organization, or NULL if the token is unknown, used or expired.
CREATE FUNCTION accept_invitation(p_token_hash bytea)
RETURNS uuid LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE
    v_user uuid := current_app_user();
    v_inv  invitations%ROWTYPE;
BEGIN
    IF v_user IS NULL THEN
        RAISE EXCEPTION 'app.user_id is not set';
    END IF;
    SELECT * INTO v_inv FROM invitations i
    WHERE i.token_hash = p_token_hash AND i.accepted_at IS NULL AND i.expires_at > now()
    FOR UPDATE;
    IF NOT FOUND THEN
        RETURN NULL;
    END IF;
    INSERT INTO memberships (org_id, user_id, role) VALUES (v_inv.org_id, v_user, v_inv.role)
    ON CONFLICT (org_id, user_id) DO NOTHING;
    UPDATE invitations SET accepted_at = now() WHERE id = v_inv.id;
    RETURN v_inv.org_id;
END $$;

-- Customer actions that street_app can't do with its own privileges: claims, transfers,
-- ending a deployment, and reading the Stripe customer id. Same rules as above (SECURITY
-- DEFINER, search_path pinned, street_app only). Each one except the public
-- claim_code_status acts for app.org_id and checks app.user_id's role there itself; none
-- takes the caller's organization as a parameter it trusts.

-- The signed-in user's role in an organization, or NULL. Helper for the functions below;
-- nobody else can call it.
CREATE FUNCTION app_user_role(p_org uuid) RETURNS member_role
LANGUAGE sql STABLE SET search_path = public, pg_temp AS $$
    SELECT m.role FROM memberships m WHERE m.org_id = p_org AND m.user_id = current_app_user()
$$;

-- Marks a unit's open claims 'expired' once their deadline has passed, but only those whose
-- presence check did not pass. A claim whose magnet tap arrived in time stays open until its
-- own organization's app polls it (the phone may have lost signal at the pole), so another
-- organization can't wipe it out by starting a claim of its own. Helper for claim_start and
-- transfer_accept; nobody else can call it.
CREATE FUNCTION expire_stale_claims(p_unit_id uuid) RETURNS void
LANGUAGE sql SET search_path = public, pg_temp AS $$
    UPDATE claims SET status = 'expired'
    WHERE unit_id = p_unit_id AND status = 'awaiting_presence' AND presence_deadline < now()
      AND (presence_event_at IS NULL
           OR presence_event_at NOT BETWEEN created_at AND presence_deadline)
$$;

-- GET /claim/{code}, public: what the setup page should say, and nothing about the owner.
--   unknown | ready (unowned, can be claimed) | owned (needs a transfer code) | unavailable
CREATE FUNCTION claim_code_status(p_code text) RETURNS text
LANGUAGE sql STABLE SECURITY DEFINER SET search_path = public, pg_temp AS $$
    SELECT coalesce((
        SELECT CASE
                   WHEN u.org_id IS NULL AND u.state IN ('in_stock', 'shipped') THEN 'ready'
                   WHEN u.org_id IS NOT NULL AND u.state IN ('active', 'suspended') THEN 'owned'
                   ELSE 'unavailable'
               END
        FROM units u WHERE u.claim_code = upper(p_code)), 'unknown')
$$;

-- Completes a claim once its presence check has passed, or at once for a unit that was
-- shipped on the claiming organization's order and never claimed. The ingest worker sets
-- claims.presence_event_at when the unit's presence event (magnet tap) arrives; the app then
-- calls this while polling GET /claims/{id}, as an admin or member. A claim whose presence
-- check passed in time can still be completed after its deadline. Returns true when the unit
-- belongs to the claim's organization. Changes the owner in the order section 4 requires: lock the unit, close its
-- open deployment, then set the owner.
CREATE FUNCTION claim_complete(p_claim_id uuid) RETURNS boolean
LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE
    v_claim claims%ROWTYPE;
    v_unit  units%ROWTYPE;
    v_tr    transfers%ROWTYPE;
    v_ok    boolean;
BEGIN
    IF (app_user_role(current_org()) IN ('admin', 'member')) IS NOT TRUE THEN
        RAISE EXCEPTION 'only an admin or member can complete a claim' USING ERRCODE = 'insufficient_privilege';
    END IF;
    SELECT * INTO v_claim FROM claims c WHERE c.id = p_claim_id AND c.org_id = current_org();
    IF NOT FOUND THEN
        RETURN false;
    END IF;
    -- 1. Lock the unit, then recheck the claim under the lock.
    SELECT * INTO v_unit FROM units u WHERE u.id = v_claim.unit_id FOR UPDATE;
    SELECT * INTO v_claim FROM claims c WHERE c.id = p_claim_id FOR UPDATE;
    IF v_claim.status <> 'awaiting_presence' THEN
        RETURN v_claim.status = 'complete';
    END IF;

    -- Presence check: the magnet tap arrived inside the claim's window, or (new claims only)
    -- the unit is still 'shipped' and is on this organization's order.
    v_ok := v_claim.presence_event_at BETWEEN v_claim.created_at AND v_claim.presence_deadline;
    IF v_ok IS NOT TRUE AND v_claim.transfer_id IS NULL AND v_unit.state = 'shipped' THEN
        v_ok := EXISTS (SELECT 1 FROM order_units ou JOIN orders o ON o.id = ou.order_id
                        WHERE ou.unit_id = v_unit.id AND o.org_id = v_claim.org_id);
    END IF;
    IF v_ok IS NOT TRUE THEN
        IF now() > v_claim.presence_deadline THEN
            UPDATE claims SET status = 'expired' WHERE id = v_claim.id;
        END IF;
        RETURN false;
    END IF;

    -- The unit must still be unowned, or still owned by the seller of a live transfer.
    IF v_claim.transfer_id IS NULL THEN
        v_ok := v_unit.org_id IS NULL AND v_unit.state IN ('in_stock', 'shipped');
    ELSE
        SELECT * INTO v_tr FROM transfers t WHERE t.id = v_claim.transfer_id FOR UPDATE;
        v_ok := v_tr.completed_at IS NULL AND v_tr.expires_at > now()
                AND v_tr.to_org_id = v_claim.org_id AND v_unit.org_id = v_tr.from_org_id
                AND v_unit.state IN ('active', 'suspended');
    END IF;
    IF v_ok IS NOT TRUE THEN
        UPDATE claims SET status = 'rejected' WHERE id = v_claim.id;
        RETURN false;
    END IF;

    -- 2. Close the open deployment (the old owner's), 3. change the owner.
    UPDATE deployments SET ended_at = clock_timestamp()
    WHERE unit_id = v_unit.id AND ended_at IS NULL;
    UPDATE units
    SET org_id = v_claim.org_id, state = 'active', updated_at = now(),
        -- the included year starts now, unless a job already started it (delivery + 60 days)
        service_paid_until = coalesce(service_paid_until, (current_date + interval '1 year')::date)
    WHERE id = v_unit.id;
    UPDATE claims SET status = 'complete', completed_at = now() WHERE id = v_claim.id;
    UPDATE transfers SET completed_at = now() WHERE id = v_claim.transfer_id;
    INSERT INTO unit_events (unit_id, kind, from_state, to_state, actor, data)
    VALUES (v_unit.id, CASE WHEN v_claim.transfer_id IS NULL THEN 'claim' ELSE 'transfer' END,
            v_unit.state, 'active', 'customer:' || v_claim.user_id,
            jsonb_build_object('claim_id', v_claim.id, 'from_org_id', v_unit.org_id,
                               'to_org_id', v_claim.org_id));
    RETURN true;
END $$;

-- POST /claims {code}: a signed-in admin or member claims an unowned unit for the current
-- organization. Returns the claim id, or NULL if the code is unknown, the unit isn't
-- claimable (owned units need transfer_accept), or another organization has a claim in
-- progress. The claim waits up to 10 minutes for the presence check, except for a unit on
-- this organization's order, which claim_complete finishes at once.
CREATE FUNCTION claim_start(p_code text) RETURNS uuid
LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE
    v_org  uuid := current_org();
    v_unit units%ROWTYPE;
    v_open claims%ROWTYPE;
    v_id   uuid;
BEGIN
    IF (app_user_role(v_org) IN ('admin', 'member')) IS NOT TRUE THEN
        RAISE EXCEPTION 'only an admin or member can claim a unit' USING ERRCODE = 'insufficient_privilege';
    END IF;
    SELECT * INTO v_unit FROM units u WHERE u.claim_code = upper(p_code) FOR UPDATE;
    IF NOT FOUND OR v_unit.org_id IS NOT NULL OR v_unit.state NOT IN ('in_stock', 'shipped') THEN
        RETURN NULL;
    END IF;
    PERFORM expire_stale_claims(v_unit.id);
    SELECT * INTO v_open FROM claims c WHERE c.unit_id = v_unit.id AND c.status = 'awaiting_presence';
    IF FOUND THEN
        RETURN CASE WHEN v_open.org_id = v_org THEN v_open.id END;
    END IF;
    INSERT INTO claims (unit_id, org_id, user_id, presence_deadline)
    VALUES (v_unit.id, v_org, current_app_user(), now() + interval '10 minutes')
    RETURNING id INTO v_id;
    PERFORM claim_complete(v_id);
    RETURN v_id;
END $$;

-- POST /transfers: an admin of the owning organization opens a 30-day transfer window. The
-- API generates the one-time code, shows it once and passes its sha256 here. An earlier
-- unused code for the same unit stops working. Returns the transfer id, or NULL if the unit
-- isn't the current organization's.
CREATE FUNCTION transfer_create(p_unit_id uuid, p_code_hash bytea, p_include_history boolean DEFAULT false)
RETURNS uuid LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE
    v_org uuid := current_org();
    v_id  uuid;
BEGIN
    IF app_user_role(v_org) IS DISTINCT FROM 'admin' THEN
        RAISE EXCEPTION 'only an admin can transfer a unit' USING ERRCODE = 'insufficient_privilege';
    END IF;
    PERFORM 1 FROM units u WHERE u.id = p_unit_id AND u.org_id = v_org FOR UPDATE;
    IF NOT FOUND THEN
        RETURN NULL;
    END IF;
    UPDATE transfers SET expires_at = now()
    WHERE unit_id = p_unit_id AND completed_at IS NULL AND expires_at > now();
    INSERT INTO transfers (unit_id, from_org_id, code_hash, include_history, created_by, expires_at)
    VALUES (p_unit_id, v_org, p_code_hash, p_include_history, current_app_user(), now() + interval '30 days')
    RETURNING id INTO v_id;
    RETURN v_id;
END $$;

-- POST /transfers/accept {claim code, transfer code}: the buyer, signed in to the receiving
-- organization, scanned the unit's QR code and typed the seller's transfer code. Starts a
-- claim that still needs the presence check (claim_complete moves the unit). Returns the
-- claim id, or NULL if the codes don't match a live transfer or another claim is in progress.
CREATE FUNCTION transfer_accept(p_claim_code text, p_code_hash bytea)
RETURNS uuid LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
DECLARE
    v_org  uuid := current_org();
    v_unit units%ROWTYPE;
    v_tr   transfers%ROWTYPE;
    v_open claims%ROWTYPE;
    v_id   uuid;
BEGIN
    IF (app_user_role(v_org) IN ('admin', 'member')) IS NOT TRUE THEN
        RAISE EXCEPTION 'only an admin or member can accept a transfer' USING ERRCODE = 'insufficient_privilege';
    END IF;
    SELECT * INTO v_unit FROM units u WHERE u.claim_code = upper(p_claim_code) FOR UPDATE;
    IF NOT FOUND THEN
        RETURN NULL;
    END IF;
    SELECT * INTO v_tr FROM transfers t
    WHERE t.unit_id = v_unit.id AND t.code_hash = p_code_hash
      AND t.completed_at IS NULL AND t.expires_at > now()
      AND t.from_org_id = v_unit.org_id AND t.from_org_id <> v_org
      AND (t.to_org_id IS NULL OR t.to_org_id = v_org)
    FOR UPDATE;
    IF NOT FOUND THEN
        RETURN NULL;
    END IF;
    PERFORM expire_stale_claims(v_unit.id);
    SELECT * INTO v_open FROM claims c WHERE c.unit_id = v_unit.id AND c.status = 'awaiting_presence';
    IF FOUND THEN
        RETURN CASE WHEN v_open.org_id = v_org AND v_open.transfer_id = v_tr.id THEN v_open.id END;
    END IF;
    UPDATE transfers SET to_org_id = v_org WHERE id = v_tr.id;
    INSERT INTO claims (unit_id, org_id, user_id, transfer_id, presence_deadline)
    VALUES (v_unit.id, v_org, current_app_user(), v_tr.id, now() + interval '10 minutes')
    RETURNING id INTO v_id;
    RETURN v_id;
END $$;

-- POST /deployments/{id}/end: an admin or member closes one of the current organization's
-- open deployments. Returns false if there is no such deployment. Uses clock_timestamp()
-- rather than now() so a deployment created earlier in the same transaction still ends after
-- it started.
CREATE FUNCTION end_deployment(p_id uuid) RETURNS boolean
LANGUAGE plpgsql SECURITY DEFINER SET search_path = public, pg_temp AS $$
BEGIN
    IF (app_user_role(current_org()) IN ('admin', 'member')) IS NOT TRUE THEN
        RAISE EXCEPTION 'only an admin or member can end a deployment' USING ERRCODE = 'insufficient_privilege';
    END IF;
    UPDATE deployments SET ended_at = clock_timestamp()
    WHERE id = p_id AND org_id = current_org() AND ended_at IS NULL;
    RETURN FOUND;
END $$;

-- /billing/portal: an admin of the current organization gets its Stripe customer id, to open
-- Stripe's billing portal. Any other organization, or a non-admin, is refused.
CREATE FUNCTION get_stripe_customer_id(p_org uuid) RETURNS text
LANGUAGE plpgsql STABLE SECURITY DEFINER SET search_path = public, pg_temp AS $$
BEGIN
    IF p_org IS DISTINCT FROM current_org() OR app_user_role(p_org) IS DISTINCT FROM 'admin' THEN
        RAISE EXCEPTION 'not an admin of organization %', p_org USING ERRCODE = 'insufficient_privilege';
    END IF;
    RETURN (SELECT o.stripe_customer_id FROM organizations o WHERE o.id = p_org);
END $$;

REVOKE ALL ON FUNCTION app_user_role(uuid) FROM PUBLIC;
REVOKE ALL ON FUNCTION expire_stale_claims(uuid) FROM PUBLIC;
DO $$
DECLARE f text;
BEGIN
    FOREACH f IN ARRAY ARRAY['resolve_user(text, text, text)', 'resolve_api_key(text, bytea)',
                             'resolve_embed(text)', 'accept_invitation(bytea)',
                             'claim_code_status(text)', 'claim_start(text)', 'claim_complete(uuid)',
                             'transfer_create(uuid, bytea, boolean)', 'transfer_accept(text, bytea)',
                             'end_deployment(uuid)', 'get_stripe_customer_id(uuid)'] LOOP
        EXECUTE format('REVOKE ALL ON FUNCTION %s FROM PUBLIC', f);
        EXECUTE format('GRANT EXECUTE ON FUNCTION %s TO street_app', f);
    END LOOP;
END $$;

COMMIT;
