# Software sketch: components and database

A first sketch of the software Street Ops needs to run the business workflow below, and the
database behind it. It builds on the choices in [cloud-architecture.md](cloud-architecture.md)
(PostgreSQL, the existing FastAPI code, Particle → SQS ingest, Cognito sign-in) and
[setup-and-onboarding.md](setup-and-onboarding.md) (claim IDs, presence check, SIM timing).

The database is in [schema.sql](schema.sql). It loads into PostgreSQL 17, and a smoke test
walked one unit through the proposed workflow below. The test checked that a re-sent event is ignored,
that a unit can't have two open deployments, that one organization can't read or write
another's rows, and that a unit in its included first year isn't billed.

## The workflow

### As first proposed

1. Receive parts
2. Scan the QR code on the Boron to activate it on our server
3. Generate a QR code for customer activation
4. Assemble
5. Ship to the customer
6. Customer scans the QR code, logs in, and gets an embeddable, customizable dashboard and an API
   for every unit they own
7. Bill monthly

### Proposed changes

The steps work, but a few changes make it faster at the bench, harder to get wrong, and
smoother for the customer:

| Change | Why |
|---|---|
| **Add step 0: the order.** Create the customer's organization and send them an invitation when they order, not when the box arrives | The dashboard is waiting when the unit arrives, and units can be linked to the customer before shipping |
| **Register Borons in bulk at receiving.** Particle sends tray orders with a list of device IDs; import the whole list into the Particle product and the database in one go | Saves a Particle API round trip per unit at the bench. Per-unit scanning still happens, at the build station, to link the physical board to its label |
| **"Activate" means register, not switch on.** The SIM goes on only for the factory test, then off until the customer claims the unit | A live SIM costs money every month (Particle bills a device for any month it's online). Units on the shelf or in transit should cost nothing |
| **Combine 2–4 into one build-and-test station,** and **print the customer label only after the unit passes the factory test** | One pass per unit at one bench. A failed unit never gets a label or claim code, and a label can't end up on the wrong unit, because it's printed for the unit on the bench at that moment |
| **Add an explicit factory test** (radar self-test, cloud publish, a test vehicle) and charge the battery to storage level before packing | It's missing from the list, and it's what catches bad radar wiring or power, like the brown-out seen on the bench. Lithium cells keep best and ship more safely around 30–60 % charge |
| **Link units to the order when packing** (scan each label into the order) | When the customer scans the QR code, the unit is already theirs: no presence check, no "which organization?" question. The QR code and presence check still cover resale and transfers |
| **Start the included year at activation, but no later than 60 days after delivery** | Billing from shipping charges customers for units still in boxes. Billing from activation alone lets a unit sit unactivated for a year and still get its full free year |
| **Offer annual invoicing as well as monthly** | Cities and counties usually pay by purchase order once a year. Monthly card billing suits small customers |
| **Add the ongoing steps:** firmware updates, alerts, support, returns, transfer and retirement | Most of the software effort after launch goes here |

### Proposed workflow

| # | Step | Who | Software |
|---|---|---|---|
| 0 | Customer orders (web checkout or purchase order). Organization created, customer invited | Customer, staff | Website checkout or factory console → Stripe, email |
| 1 | Receive parts. Import the Boron tray's device IDs into the Particle product and the database (state `registered`) | Staff | Factory console → Particle API |
| 2 | Build station: scan the Boron sticker, assemble, power on, factory test. On a pass: print the QR label (claim code), apply it, SIM off, charge to storage level (`in_stock`) | Staff | Factory console → Particle API, label printer |
| 3 | Pack and ship: scan the unit labels into the order, which links them to the customer (`shipped`); tracking emailed | Staff | Factory console |
| 4 | Customer installs: scans the QR code, signs in (already invited), confirms the site, aims using live mode. The SIM goes on and the unit becomes `active` | Customer | Customer app |
| 5 | Customer uses it: dashboards, embeds and the API, across all their units | Customer | Customer app, embeds, public API |
| 6 | Billing: monthly or annual, per active unit after the included year | System | Billing job + Stripe |
| 7 | Ongoing: firmware updates, late-device and low-battery alerts, support, returns, transfer, retirement | Staff, system | Jobs, factory console |

The rest of this document follows the proposed workflow.

## Components

```mermaid
flowchart LR
    subgraph Device
        FW[Firmware<br/>speed_survey, presence, selftest]
    end
    subgraph Particle
        PC[Particle Cloud<br/>product, groups, SIMs, Ledger]
    end
    subgraph AWS["AWS (Lightsail to start)"]
        Q[(SQS queue)]
        W[Ingest worker]
        API[Street Ops backend<br/>FastAPI]
        J[Scheduled jobs]
        DB[(PostgreSQL)]
        S3[(S3 archive)]
    end
    subgraph Web
        FC[Factory console<br/>ops.street-ops.com]
        APP[Customer app<br/>app.street-ops.com]
        EMB[Embeds<br/>iframe / script]
        PUB[Public API<br/>api.street-ops.com/v1]
    end
    ST[Stripe]
    COG[Cognito]

    FW -- events --> PC -- integration --> Q --> W --> DB
    API <--> DB
    J <--> DB
    J --> S3
    API -- serial lookup, import, SIM, Ledger --> PC
    FC & APP & EMB & PUB --> API
    APP -- sign-in --> COG
    API <-- subscriptions, webhooks --> ST
```

One backend codebase (FastAPI, grown from today's [`api/`](../api/)) serves every web surface,
with separate routers and auth for each. Two extra processes run from the same code: the
**ingest worker** and the **scheduled jobs**. Keeping it one codebase and one database is the
simplest thing that works for the first few hundred units.

| Component | What it does | Built from |
|---|---|---|
| **Firmware** | Publishes `speed_survey`; adds a `presence` event (magnet tap), a `selftest` event after boot, Ledger-driven settings, 15-minute windows, back-off when the SIM is off | Today's firmware ([setup-and-onboarding.md §8](setup-and-onboarding.md#8-firmware-changes-this-flow-needs)) |
| **Particle product** | Fleet container: device groups `factory`, `inventory`, `field`, `beta`, `rma`, `retired`; SQS integration; product API user | Configuration, not code |
| **Particle client** (backend module) | Wraps the Particle calls: serial → device ID lookup, import into the product, set group, SIM activate/deactivate, write Ledger, read vitals | New, small |
| **Ingest worker** | Long-polls SQS; stores each event in `raw_events`; parses `speed_survey` into `reports`/`vehicles`, attributing them to the unit's deployment with `ended_at IS NULL` for the unit's current owner (org, site) and applying the cosine correction; records `presence` events on the unit's open claim (`claims.presence_event_at`) and routes `selftest` events to factory tests; updates `units.last_seen_at` and battery | Today's `parse_event()` / `store_event()` |
| **Factory console** | Staff-only web pages for steps 0–3 and support (below) | New |
| **Customer app** | Claim flow, organizations and members, sites and deployments, dashboards and the dashboard builder, API keys, embed tokens, billing page | New (web front end) |
| **Public API** | `/v1/…` for customers' own code: today's endpoints, scoped to the organization, plus sites and deployments | Today's `api/` endpoints |
| **Embed service** | Read-only dashboards in the customer's own website, scoped by an embed token | New |
| **Billing** | Monthly usage calculation, Stripe subscriptions and invoices, webhook handling, suspension | New, mostly Stripe |
| **Scheduled jobs** | Partitions, hourly rollups, late-device alerts, claim expiry, monthly billing, archiving to S3 | New |
| **Email** | Invitations, late-device and low-battery alerts (SES). Invoices and receipts come from Stripe | New, small |

## Step by step

### Step 0: the order

An order comes from the website checkout (card, through Stripe Checkout) or is entered by
staff from a purchase order. Either way it creates the `orders` row and, if the customer is
new, their `organizations` row and an invitation to the buyer's email. The customer can sign
in, invite colleagues and see an empty dashboard ("3 units on the way") before the box
arrives.

### Step 1: receive parts

Particle sends tray orders with a list of device IDs. The factory console imports the list in
one go: each device is added to the Particle product (group `factory`) and gets a `units` row
in state `registered`, with its device ID, Particle serial and ICCID from Particle's API (our
own `SO-` serial comes at step 2, with the label). The
same screen logs the other parts received (radars, batteries, enclosures) if you want stock
counts.

### Step 2: build and test station

One bench and one pass per unit. The Boron's data-matrix sticker holds its **Particle serial**
and a "mobile secret". The console reads the serial and **throws the secret away**: it never
reaches the server.

```mermaid
sequenceDiagram
    actor Staff
    participant FC as Factory console
    participant API as Backend
    participant P as Particle Cloud
    participant U as Unit
    Staff->>FC: scan Boron sticker (USB 2D scanner or phone camera)
    FC->>API: GET /ops/units?particle_serial=...
    API-->>FC: unit record (registered at receiving) and build checklist
    Staff->>U: assemble (radar, power board, battery, enclosure), power on
    FC->>API: POST /ops/units/{id}/test
    API->>P: activate SIM
    U->>P: selftest event (radar version, readings, battery, signal)
    Staff->>U: wave a hand or drive a test car past
    U->>P: speed_survey with at least one vehicle
    P->>API: via SQS -> ingest worker -> factory_tests
    API-->>FC: PASS
    API->>API: assign serial SO-xxxxxxx and claim code
    FC->>Staff: print 2 labels (lid + quick-start card)
    API->>P: deactivate SIM, group = inventory
    FC->>Staff: "charge to storage level, then shelve" (state in_stock)
```

- **The label is printed only on a pass,** for the unit on the bench. A failed unit gets no
  claim code, and a label can't end up on the wrong unit. A failed test shows which check
  failed: no radar reply, no readings, no publish, low battery or weak signal.
- **Our serial** (`SO-2700123`) is sequential and printed as text; the **claim code** is random
  (12 Crockford base32 characters, about 60 bits) and is what the QR code holds:
  `https://street-ops.com/s/<claim_code>`.
- A 2-inch thermal label printer (ZPL) is the usual choice; a PDF fallback lets any printer
  work.
- Scanning a Boron that wasn't imported at receiving (a spare, or a single unit) registers it
  on the spot with Particle's serial lookup.
- **Optional burn-in:** leave finished units publishing on the bench for a few hours before
  the SIM goes off, to catch intermittent faults. It costs a few data operations per unit.

### Step 3: pack and ship

Staff open the order, scan each unit's label to allocate it (`order_units`), and enter the
tracking number (`shipments`). The units' state becomes `shipped`, and they're now linked to
the customer's organization through the order. The customer gets the tracking number and
a "your units are on the way" email.

### Step 4: the customer installs

Because the units were linked to the order, the usual case is short: the customer signs in
(they were invited at step 0), the unit is already theirs, and they go straight to the site
details. The **presence check** (a magnet tap on the unit) is needed only when the unit
isn't linked to the person's organization: a resale, a transfer, or a unit bought through a
reseller.

```mermaid
sequenceDiagram
    actor C as Customer (phone at the pole)
    participant APP as Customer app
    participant API as Backend
    participant P as Particle Cloud
    participant U as Unit
    C->>APP: scan QR -> street-ops.com/s/<claim_code>
    APP->>API: GET /claim/<code> (status only: "ready to set up")
    C->>APP: sign in (invited at order time)
    APP->>API: POST /claims {code}
    API->>P: reactivate SIM, group = field
    alt unit linked to this customer's order
        API->>API: claim complete
    else resale, transfer or reseller unit
        API-->>APP: "Hold the magnet to the logo"
        U->>P: presence event (magnet tap)
        P->>API: via SQS -> ingest worker
        API->>API: claim complete
    end
    API->>API: unit.org_id = org, state = active, included year starts
    C->>APP: confirm location (phone GPS), site name, speed limit, directions, beam angle
    APP->>API: POST /sites, POST /deployments
    API->>P: write device Ledger (window, invert, LED)
    APP->>C: live mode: each vehicle shows on screen for 10 minutes, to check the aim
    APP->>C: "Connected", link to dashboard
```

The site details can also be entered at a desk beforehand, so the visit to the pole is just
scan, mount and check the aim.

### Step 5: the customer uses the data

The customer has:

- **Dashboard** at `app.street-ops.com/<org-slug>`: a map of all their sites, then per site the
  15-minute/hourly volumes by direction, p50/p85, the speed histogram, % over the limit, and
  battery and signal. The default dashboard is created automatically; the **dashboard builder**
  lets them add, remove and arrange widgets (KPI tile, volume chart, speed chart, histogram,
  map, table), pick sites and time ranges, and set a logo and accent colour.
  Each dashboard is one JSON document (`dashboards.config`), so widget types can be added
  without database changes.
- **All their units in one place.** Everything is scoped to the organization, so a customer
  with 12 units sees 12 sites on the map, and can compare sites or combine them in a widget.
  Members can be invited as admin, member or viewer.
- **Embeds.** An admin creates an embed token for a dashboard and lists the websites allowed to
  show it. They get:
  - an iframe: `<iframe src="https://app.street-ops.com/embed/<public_id>">`, or
  - a script tag: `<script src="https://app.street-ops.com/embed.js" data-dashboard="<public_id>">`,
    which renders the widgets inside their own page and takes CSS variables for styling.

  The server sends `Content-Security-Policy: frame-ancestors <allowed origins>`, so the embed
  only works on their own sites. Embeds are read-only, see only that dashboard's sites, and by
  default show summaries but not individual vehicles. Tokens can be revoked at any time.
  The `public_id` in the URL is a bearer secret: with no allowed origins (link sharing) anyone
  who has it can view the dashboard, and the origin check only stops other sites framing it,
  not a script fetching the data. It is at least 128 random bits, base64url encoded.
- **API keys** for their own systems: created in the app, shown once, scoped
  (`read:data`, `read:sites`), rate-limited per key. The API is today's, plus organization
  scoping and site/deployment filters ([cloud-architecture.md §6](cloud-architecture.md#6-how-the-existing-api-evolves)).

### Step 6: billing

Stripe holds the money side: customers, payment methods, invoices, receipts, card retries and
the self-service billing portal. The database explains every charge.

- **Pricing unit: one active unit for one month.** A unit is billable while it's `active` and
  past its `service_paid_until` date.
- **The included year** starts when the unit is activated, or 60 days after delivery if it
  hasn't been activated by then. `service_paid_until` is set from whichever comes first.
- **Monthly job** (on the 1st): for each organization, list the units billable at any time in
  the previous month (`billing_lines`, with days active), compute the total (`billing_periods`),
  and either set the Stripe subscription quantity or report metered usage. Stripe then
  invoices and charges.
- **Municipal customers** often pay by purchase order: use Stripe invoices with net-30 terms
  instead of card billing, or an annual prepaid plan (a `plans` row) that sets
  `service_paid_until` a year ahead.
- **Stripe webhooks** (`invoice.paid`, `invoice.payment_failed`, `customer.subscription.*`)
  are stored in `stripe_events` first, then processed, so a repeated webhook is harmless.
- **Non-payment:** `past_due` → reminders → after the grace period, `suspended`: SIMs
  deactivated (which also stops the Particle charges), data read-only. Paying reactivates.
- **Cost check:** the same job compares billable units with Particle's device count for the
  month, so a SIM left on by mistake shows up before Particle's invoice does.

### Step 7: ongoing

| Task | How |
|---|---|
| Firmware updates | Upload to the Particle product, release to the `beta` group, then everyone. The console shows each unit's firmware version |
| Alerts | A job emails the organization's admins when a unit sends no report for 3 hours, or the battery drops below 20 % |
| Support | Staff look up any unit by serial, claim code or device ID, and see its `unit_events` history, last reports and vitals |
| Returns (RMA) | SIM off, group `rma`, deployment closed. After repair and a new factory test it gets a new claim code and label |
| Transfer and resale | See [setup-and-onboarding.md §6](setup-and-onboarding.md#6-transfer-resale-and-decommissioning) |
| Retirement | SIM off, group `retired`, the unit no longer billed; its data stays with the organization |

## Backend routes (sketch)

| Surface | Auth | Routes |
|---|---|---|
| Factory console | Staff sign-in (`users.is_staff`) | `POST /ops/receiving/import` (tray list), `GET /ops/units?particle_serial=` (scan), `POST /ops/units` (single unit), `POST /ops/units/{id}/label`, `POST /ops/units/{id}/test`, `GET /ops/units?state=`, `POST /ops/orders`, `POST /ops/orders/{id}/allocate`, `POST /ops/shipments`, `POST /ops/units/{id}/rma` |
| Claim | Public (status only), then signed-in user | `GET /claim/{code}`, `POST /claims`, `GET /claims/{id}` (polls for the presence check), `POST /transfers`, `POST /transfers/accept` (claim code + transfer code) |
| Customer app | Cognito session + organization role | `/orgs`, `/orgs/{id}/members`, `/invitations`, `/sites`, `/deployments`, `POST /deployments/{id}/end`, `/dashboards`, `/embed-tokens`, `/api-keys`, `/billing/portal` (redirects to Stripe's portal) |
| Public API | `X-API-Key` | `/v1/sites`, `/v1/devices`, `/v1/reports`, `/v1/vehicles`, `/v1/summary`, CSV variants, `/v1/health` |
| Embeds | Embed token in the URL + allowed origins | `/embed/{public_id}`, `/embed.js`, `/embed/{public_id}/data/...` (read-only, cached for a minute) |
| Ingest | SQS (no public route); webhook fallback with a secret header | `POST /ingest/particle` |
| Stripe | Stripe signature check | `POST /webhooks/stripe` |

**Tenant isolation:** each request resolves its organization (from the session, API key or
embed token), then runs `SET LOCAL app.org_id = …` in its database transaction. PostgreSQL's
row-level security then refuses other organizations' rows even if a query forgets its `WHERE`
clause. Staff tools, the ingest worker and most background jobs use a separate database role
(`street_ops`) that bypasses this. The partition and retention jobs are different: they
connect as the role that owns the tables (the one that loaded schema.sql), not `street_ops`,
because only the owner can create, detach or drop partitions.

Resolution runs through a few database functions, because the app's role can't read
`api_keys`, `embed_tokens` or `invitations` before `app.org_id` is set:

| Caller | Resolution |
|---|---|
| Signed-in user | `resolve_user(cognito_sub, email)` returns the user's id (creating the row on first sign-in), or nothing if the email is already linked to another sign-in, which support resolves by hand; the request sets `app.user_id`. The user can then read their own memberships (the org picker), and the API checks the chosen organization is one of them before setting `app.org_id` |
| Invitation link | `accept_invitation(token_hash)`, with `app.user_id` set, adds the membership and returns the organization |
| API key | `resolve_api_key(prefix, key_hash)` returns the organization and scopes |
| Embed | `resolve_embed(public_id)` returns the organization, dashboard and allowed origins |

The request path never uses the bypass role. Some routes need rows or columns the app's role
can't touch directly: units it doesn't own yet, claims, transfers, a deployment's dates, and
the Stripe customer id. Those go through more database functions. Except for the public
`claim_code_status`, each one acts only for the organization in `app.org_id` and checks the
signed-in user's role there itself, so an API key or embed session can't call them:

| Route | Database access as the app's role |
|---|---|
| `GET /claim/{code}` | `claim_code_status(code)`: `ready`, `owned`, `unavailable` or `unknown`, nothing about the owner |
| `POST /claims` | `claim_start(code)` (admin or member): starts a claim on an unowned unit. A unit on the organization's own order is claimed at once; otherwise the claim waits 10 minutes for the presence check |
| `GET /claims/{id}` | Reads `claims` (own organization only), then `claim_complete(id)` (admin or member). It moves the unit only if the presence event arrived before the deadline (or the unit is on the organization's order), and in the required order: lock the unit, close its open deployment, set the owner. A claim whose presence check passed stays open past its deadline until its own app polls it; another organization's new claim expires only claims that never passed |
| `POST /transfers` | `transfer_create(unit, code_hash)` (admin of the owner): opens a 30-day window; a newer code replaces an older one |
| `POST /transfers/accept` | `transfer_accept(claim_code, code_hash)` (admin or member of the buyer): starts a claim that still needs the presence check; `claim_complete` finishes it |
| `/deployments` | Insert directly with the site, unit and mounting columns; update only the site and mounting columns. To change the unit, end the deployment and create a new one. `started_at` is always the insert time and `ended_at` is never written by the app |
| `POST /deployments/{id}/end` | `end_deployment(id)` (admin or member): sets `ended_at` to now, own organization only |
| `/orgs` (settings) | Updates `name`, `timezone` and `units_of_speed` directly, for the current organization only |
| `/billing/portal` | `get_stripe_customer_id(org)` (admin): the current organization's id only, anything else is refused |

Customers can read survey data and billing records but not write them: only the ingest
worker and the billing job do. A deployment's site and unit, and an embed token's dashboard,
must belong to the same organization. A unit's owner can't change while it has an open
deployment, so a claim, transfer or release locks the unit, closes its open deployment, then
changes the owner. The ingest worker attributes each report to the deployment with
`ended_at IS NULL` for the unit's current owner; if there is none, the report is kept without
an organization, like factory-test data. Because the app can't write `ended_at` or
`started_at`, a customer can't keep a deployment open with a future end date or backdate it
to before they owned the unit.

## Database

The full definitions are in [schema.sql](schema.sql). In outline:

```
units ──< unit_events            hardware life: registered → assembled → tested → labeled →
  │   ──< factory_tests          in_stock → shipped → active (→ suspended / rma / retired)
  │   ──< labels
  │
organizations ──< memberships >── users (Cognito subject)
  │           ──< invitations
  │           ──< api_keys
  │           ──< sites ──< deployments >── units
  │           ──< dashboards ──< embed_tokens
  │           ──  subscriptions >── plans
  │           ──< billing_periods ──< billing_lines >── units
  │
orders ──< order_units >── units      claims >── units, organizations, users
       ──< shipments                  transfers >── units

raw_events                (partitioned by month; ~90 days, then S3)
reports ──< vehicles      (partitioned by month; tagged with org, site, deployment)
hourly_rollups            (per site and direction; kept for the life of the account)
stripe_events             (webhook log)
```

Design points:

- **`units` is the hub.** One row per physical unit holds its identities (our serial, Particle
  device ID and serial, ICCID, claim code), its lifecycle state, and its owner. Every change is
  also written to `unit_events`, so support can see a unit's full history.
- **Sites and deployments separate the place from the hardware.** A site's history continues
  when its unit is swapped, and a unit's data never mixes between owners. Each report is
  tagged with the unit's open deployment (`ended_at IS NULL`) for its current owner.
- **Survey data keeps today's shape** (`reports` and `vehicles`, deduplicated on unit and publish
  time), plus `org_id`, `site_id` and `deployment_id`. Vehicle speeds are stored both raw and
  cosine-corrected.
- **Monthly partitions** make retention cheap: archive a month to S3, then drop its
  partitions. A job creates the next month's partitions in advance. Because `vehicles`
  references `reports`, the vehicles partition goes first; the reports partition is then
  detached and dropped (`DETACH PARTITION`, then `DROP TABLE`, never `DROP … CASCADE`). The
  exact steps are in schema.sql, section 5. These jobs run as the table-owning role, not
  `street_ops`.
- **Dashboards are JSON documents.** New widget types need no database changes.
- **Secrets are stored hashed:** API keys, invitation tokens and transfer codes. An API key's
  first 12 characters (`so_live_` plus 4 random) are kept as a prefix so support can tell keys
  apart; the prefix isn't unique. Claim codes aren't secret (the presence check protects the
  claim), so they're stored as text. Embed `public_id`s are secrets but must appear in the
  customer's embed code again and again, so they're stored as text and made long enough
  (128 random bits) that they can't be guessed.

## Build order

| Phase | Build | Enough for |
|---|---|---|
| **A: pilot** (a few units, friendly customers) | Postgres schema; ingest worker; factory console as a few pages or a CLI (scan, label, test); claim flow linked to the order (presence check optional); one fixed dashboard per organization; API keys; Stripe invoices created by hand | First paying pilots |
| **B: launch** | Presence check (firmware + flow); dashboard builder and embeds; automated monthly billing and suspension; transfers; email alerts | Selling without hand-holding |
| **C: scale** | Hourly rollups and S3 archiving; study reports (PDF); SSO for cities; fleet health page for staff; move from Lightsail to RDS/ECS when needed | Hundreds of units |

What carries over from today's code: `store.py`'s event parsing and validation, `stats.py`'s
percentile and histogram maths, and most of `main.py`'s query endpoints. The SQLite store
becomes Postgres, and every query gains organization scoping.

## Open decisions

- **Skipping the presence check for order-linked units** (proposed above) relies on the
  customer's account: someone who steals a delivered box still can't claim it without signing
  in as the buyer's organization. If that isn't enough for some customers, keep the magnet tap
  for everyone.
- **Billing granularity:** whole months (simple, matches Particle's billing) versus prorated
  days (fairer for short studies). The schema records days active, so either works.
- **Short-term studies:** speed studies often last 1–2 weeks. A "study rental" plan (unit
  shipped, used, returned) would need `rental` states and a return flow.
- **Front end:** a single-page app (React/Svelte, served from S3 + CloudFront) or server-rendered
  pages from FastAPI (htmx). The embeds need a small script bundle either way.
- **Label printer and scanner hardware** for the factory bench.
