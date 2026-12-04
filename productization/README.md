# Street Ops productization plan

A plan for turning the OPS_Speed prototype into **Street Ops** (working name; home: `street-ops.com`): a solar-powered radar unit with built-in cellular. A customer mounts it on a pole, scans a QR code, and sees speed-survey data in a web app.

Facts were checked on **2026-12-04**. Labels used in all files:

- **[S]**: sourced, with a link.
- **[E]**: my estimate, with the working shown.
- **[A]**: an assumption I couldn't verify.

## Executive summary

The prototype works end to end: an OPS243-C radar feeds a Particle Boron, which publishes one `speed_survey` summary per window, and a FastAPI + SQLite service turns those into counts, 85th-percentile speeds and histograms. What a product still needs is mostly outside the firmware: a multi-customer cloud, a claim flow, an enclosure, certification, and a power system that lasts a northern winter.

Main recommendations:

1. **Production module: Particle M404 M-SoM on your own carrier board** (Solar 2S charger, fuel gauge, radar load switch, M.2 SoM socket). Size the 3.3 V rail for the M-SoM (500 mA) and the B404X B-SoM also fits, as a fallback. The single-unit Boron SKU is discontinued; it now ships only as a kit or a tray of 50 ([Particle community, 2026-01-20](https://community.particle.io/t/is-the-brn404x-not-available/70926)) [S]. The M404 adds GNSS (own location, theft detection) and is Particle's current platform. See [compliance-and-manufacturing.md](compliance-and-manufacturing.md#cellular-module-choice).
2. **Cloud: keep the FastAPI code, move it to PostgreSQL, host on AWS.** Events arrive through Particle's native **SQS integration** (a durable queue); sign-in through **Amazon Cognito**; organizations and sites in your own database. About $50 a month at 100 devices and $60–110 at 1,000 [E]. Lambda + DynamoDB would host for less, but the rewrite costs more than the difference.
3. **Ownership lives in your database, not Particle's.** Particle recommends unclaimed product devices and generally not using its "customers" feature ([device claiming](https://docs.particle.io/getting-started/cloud/device-claiming/)) [S].
4. **The QR code is a plain URL, `https://street-ops.com/s/<claim-id>`, with nothing secret in it.** Any phone camera opens the setup page, no app needed. Ownership needs a physical presence check (a magnet tap on the unit) and an unowned unit, so a photographed label is useless.
5. **Publish every 15 minutes, not 5.** That's 2,880 data operations per device per month instead of 8,600. Particle's Basic plan includes 7,200 per device (720K per 100-device block, [pricing](https://www.particle.io/pricing/)) [S], so today's firmware doesn't fit and 15 minutes fits easily. It is also the standard traffic-count interval.
6. **Fix the power budget first.** A 1.5 W radar doesn't get through a northern December on a 50 Wh battery and a 12 W charger ([costs-and-pricing.md](costs-and-pricing.md#energy-budget)). The biggest lever is the radar's Hibernate (duty-cycle) mode, which the datasheet puts at 100–300 mW average. Validate that it doesn't miss vehicles.
7. **Consider the OPS243-A (Doppler only).** The firmware ignores range anyway, the -A is cheaper, and datasheet rev M still lists the -C's FCC/IC modular approval as "pending".
8. **Pricing:** about $1,295–1,495 per unit including the first year, then $240 a year, against a hardware cost of about $540 [E]. One incumbent listed at $3,450 plus $685 for its solar kit ([WA DES contract sheet, 2022](https://apps.des.wa.gov/contracting/04616p.HoustonRadar_06-2022.pdf)) [S].

## Customer journey

| Step | What the customer does | What happens behind the scenes |
|---|---|---|
| 1. Buy | Orders online, by purchase order or by card | The unit was tested at the factory, then its SIM was **deactivated**, so it costs nothing to keep in stock. The order is linked to the unit's serial |
| 2. Unbox | Opens the box: radar unit, solar panel, pole bracket, quick-start card with QR code | The battery ships at storage charge, and the unit is in ship mode with a power switch off |
| 3. Mount | Straps the bracket to a pole 2–3 m up and aims the unit along the road at a shallow angle. Points the panel south. Turns the switch on | The firmware boots, the radar self-tests and the cellular modem waits for its SIM to be activated |
| 4. Scan | Scans the QR code with a phone camera; `street-ops.com/s/…` opens. Signs in at `app.street-ops.com` or creates an account and an organization. Taps the magnet on the unit when asked | The backend finds the unit from its claim ID and reactivates the SIM. The unit connects and reports the magnet tap (the **presence check**), and ownership passes to the organization |
| 5. Describe the site | Confirms the location on a map (phone GPS), names the site, enters the speed limit, names the two directions, gives the mounting angle | Settings go to the unit through a Particle Ledger. A **deployment** (device + site + start time) begins |
| 6. See data | Within about 15 minutes, the first report appears. A day later there are daily counts, the 85th-percentile speed and a speed histogram per direction | Events flow through Particle, the SQS queue, the ingest worker and Postgres. The web app and the API read from Postgres |
| 7. Move or finish | "End study" or "Move to a new site" in the app. Download CSV or a PDF study report | The deployment closes. The data stays with the organization |

## Recommended architecture

```mermaid
flowchart LR
  subgraph Field
    R[OPS243 radar] -->|UART| M[M404 M-SoM<br/>on carrier board]
    S[Solar panel + Solar 2S<br/>charger, 2S Li-ion] --> M
  end
  M -->|LTE-M, speed_survey<br/>every 15 min| P[Particle Cloud<br/>product, OTA, SIM, Ledger]
  P -->|native SQS integration| Q[(AWS SQS queue)]
  Q --> W[Ingest worker<br/>FastAPI codebase]
  W --> DB[(PostgreSQL<br/>orgs, sites, deployments,<br/>reports, rollups)]
  A[app.street-ops.com +<br/>api.street-ops.com<br/>FastAPI] --> DB
  U[Customer phone / browser<br/>QR: street-ops.com/s/…] -->|HTTPS| A
  A -->|sign-in| C[Amazon Cognito]
  A -->|claim, SIM, Ledger,<br/>serial lookup| P
  DB -->|nightly archive| S3[(S3: raw events,<br/>backups, exports)]
```

## Phased roadmap

| Phase | Timing [A] | Goals | Exit criteria |
|---|---|---|---|
| 0. Fix the prototype | 0–2 months | Domain and brand: USPTO trademark search on "Street Ops", matching social handles, DNS and email set up on `street-ops.com`. Fix the radar brown-out. Measure the real power draw. Test radar duty cycling against continuous counting. 15-minute windows. Create a Particle product. Point a product webhook at the existing API | Seven days on the bench and on a pole without a watchdog reset. Energy budget measured |
| 1. Pilot | 2–5 months | 10–25 units, still on the BRN404X, in an off-the-shelf enclosure. Multi-tenant API on Postgres. Basic web app with QR claim and CSV export. Particle Free plan | Three to five pilot customers (an HOA, a small city, a park) each finish a study. Counts checked against a second method (tube counter or lidar gun) |
| 2. Production design | 4–9 months | M404 carrier board, enclosure and mount, 2S3P pack, factory test fixture. EMC pre-scan, then FCC Part 15B and UN 38.3 | Certification reports in hand. 50-unit pilot build passes factory test |
| 3. Launch | 9–12 months | First 100 units. Particle Basic plan. SQS ingest. PDF reports. Online checkout and subscriptions | Paying customers. Support process running |
| 4. Scale | 12+ months | 1,000 units. Managed database with a standby (Multi-AZ). Per-customer API keys. Distributor channel | Margin targets met. Support load under control |

## Top risks

| # | Risk | Effect | Mitigation |
|---|---|---|---|
| 1 | Winter energy deficit at 1.5 W continuous | Low mode samples only 1 minute in 6, so counts become estimates | Radar Hibernate/duty cycle, 2S3P (75 Wh) pack, 20–30 W panel. Report how much of each period was covered |
| 2 | Li-ion can't charge below 0 °C [A, typical for these cells] | No charging on cold mornings, or cell damage if charged anyway | Check that the Solar 2S has a thermistor cutoff on the CN3722. Mount the battery where it gets sun. Model the winter properly |
| 3 | OPS243-C modular approval still "pending" in datasheet rev M | The final product might need its own intentional-radiator testing, at about $20–30K ([Particle certification guide](https://docs.particle.io/hardware/certification/certification/)) [S] | Use the OPS243-A, or get the -C's grant number from OmniPreSense |
| 4 | Boron supply (the single-unit SKU is already discontinued) | Production disruption | Move to an M.2 SoM carrier (M404, or B404X as fallback) |
| 5 | Particle cost step and data operations | A partly filled $299 block makes the cost per device high | 15-minute windows. Free plan up to about 30 devices. Talk to Particle sales about Professional pricing |
| 6 | Credibility with traffic engineers | Single-radar limits: lanes in the same direction aren't separated, a large vehicle can hide another, cosine error | Validation study. Publish the method. Capture the mounting angle |
| 7 | Theft and vandalism | Lost units, angry customers | GNSS move alerts (M404), tamper screws, lockable bracket |
| 8 | Webhook delivery isn't guaranteed ([webhooks](https://docs.particle.io/reference/cloud-apis/webhooks/)) [S] | Gaps in the data | SQS queue. The firmware already carries counts over after a failed publish. Show gaps, don't hide them |

## Open decisions

1. 15-minute or 5-minute windows. This also decides whether the per-vehicle list still fits in an event on most roads.
2. OPS243-A or -C.
3. M404 or B404X for production.
4. Battery size (2S2P at 50 Wh or 2S3P at 75 Wh) and panel size (20 W or 30 W).
5. Sell plus subscribe, lease, or rent per study.
6. Cognito or Clerk for sign-in.
7. US-only at launch, or Canada too (ISED).
8. Whether to keep Node-RED for anything beyond bench testing.
9. Domain and brand: keep "Street Ops" only if the trademark search is clear, and register the social handles now. The QR URLs are printed on hardware, so the name and domain need to be settled before the first production labels.

## Files

| File | What's in it |
|---|---|
| [setup-and-onboarding.md](setup-and-onboarding.md) | QR claim flow, Particle product setup, activation and billing, transfer, decommissioning, abuse cases |
| [cloud-architecture.md](cloud-architecture.md) | Options compared, the recommended stack, data model, API changes, reliability, OTA, security, street-ops.com hostnames, DNS, TLS and email |
| [costs-and-pricing.md](costs-and-pricing.md) | Energy budget and panel sizing, BOM, recurring costs at 100 and 1,000 devices, pricing models, break-even |
| [compliance-and-manufacturing.md](compliance-and-manufacturing.md) | Cellular module choice, FCC/ISED, PTCRB and carriers, enclosure, UN 38.3, factory test, labels, privacy, warranty |
| [software-sketch.md](software-sketch.md) | The business workflow from order to billing (with proposed changes), the software components for each step, backend routes, database outline, build order |
| [schema.sql](schema.sql) | PostgreSQL schema for the whole workflow: units and manufacturing, customers and access, orders, onboarding, survey data, dashboards and embeds, billing, row-level security |

One correction to the current notes: Particle documents the BRN404X as **LTE Cat-M1 only**, with no NB-IoT ([BRN404X datasheet](https://docs.particle.io/reference/datasheets/b-series/brn404x-datasheet/)) [S].
