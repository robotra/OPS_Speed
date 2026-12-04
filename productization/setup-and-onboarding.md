# Setup and onboarding

This file covers how a unit moves from the factory to a customer's account, and how it changes hands later. Sources were checked on 2026-12-04. Labels: **[S]** sourced, **[E]** estimate, **[A]** assumption.

## 1. Principles

Your database is the system of record for ownership: Particle only knows that a device belongs to your *product*. The device holds no customer secrets, only Particle's own keys. The QR code identifies the unit but isn't enough to take it over. And billing, both Particle's and the customer's, starts when the customer activates the unit, not when it ships.

## 2. Particle product setup

A **Particle product** is a fleet container in the Particle Console. It holds the devices, product firmware versions, device groups, product webhooks and integrations. Its devices are billed to your organization.

| Item | Recommendation | Source |
|---|---|---|
| Products | One per hardware platform. The Boron (platform 13) pilot and the M-SoM (platform 35) production units must be separate products, with separate firmware binaries. Billing counts devices, not products | [M-SoM from Boron migration guide](https://docs.particle.io/hardware/migration-guides/msom-boron-migration-guide/) [S] |
| Adding devices | Tray orders come with an email listing the Device IDs. Import that list into the product, in the Console or with `POST /v1/products/:product/devices`. Devices can be added before they're needed. Billing starts when a device first comes online | [Introduction to products](https://docs.particle.io/getting-started/products/introduction-to-products/), [Cloud API](https://docs.particle.io/reference/cloud-apis/api/) [S] |
| Claiming | Leave product devices **unclaimed**: "unclaimed product devices are even easier than using a single claimed account", and claiming all devices to one account is "not recommended". Don't use Particle "customers" either: "We generally recommend not using customers" (its simple-auth customers have no password reset or MFA) | [Device claiming](https://docs.particle.io/getting-started/cloud/device-claiming/) [S] |
| Device groups | `factory`, `inventory`, `field`, `beta`, `rma`, `retired`. Release firmware to `beta` first | [Introduction to products](https://docs.particle.io/getting-started/products/introduction-to-products/) [S] |
| Cloud access | A product **API user** with minimal scopes: device read and update, SIM update, Ledger, serial lookup. Its token is kept in AWS Secrets Manager | [Cloud API: API users](https://docs.particle.io/reference/cloud-apis/api/) [S] |

Particle's own setup tools don't fit a branded product: `setup.particle.io` is meant for developers and small batches, and the Particle mobile app "should not be used as part of your normal setup flow at this time" ([device claiming](https://docs.particle.io/getting-started/cloud/device-claiming/)) [S]. Build the setup flow into your own web app.

## 3. What the QR code holds

Particle's own data-matrix sticker on Gen 3 devices holds the serial number **and a "mobile secret"** (same source) [S]. Don't reuse it, and keep it covered inside the unit.

Print your own label. The QR code is a plain URL that any phone camera opens, with no app to install:

```
https://street-ops.com/s/<claim-id>
e.g. https://street-ops.com/s/K7Q2M9XD4TRF
```

- **`<claim-id>`** is 12 random Crockford base32 characters (no I, L, O or U), created at the factory. It maps in your database to the Street Ops serial (printed as text under the QR, such as `SO-2700123`), the Particle Device ID, the Particle serial and the ICCID (SIM number). At the factory, Particle's `GET /v1/serial_numbers/:serial` gives the Device ID [S]. A random ID is better than the serial in the URL because it doesn't reveal how many units you've built, and it can't be guessed from a neighbouring unit.
- **Nothing in the URL is secret.** It only opens the setup page for that unit. Ownership depends on two things the URL can't give: the unit must not already belong to an organization (or a transfer must be under way), and the person must pass the **presence check** at the unit.
- `street-ops.com/s/…` is served by the marketing site, which redirects to `app.street-ops.com` after sign-in. That keeps the printed URL short and stable even if the app moves ([cloud-architecture.md](cloud-architecture.md#12-domain-dns-tls-and-email)).

Put the label on the quick-start card and **inside the enclosure lid**, not on the outside of a mounted unit.

## 4. Setup flow

The customer runs it from a phone at the pole, after mounting and switching on.

1. **Scan the QR code.** The page shows "Street Ops SO-2700123: ready to set up", or "already registered" with a support link.
2. **Sign in or create an account** (Cognito: email and password, or Google or Microsoft; see [cloud-architecture.md](cloud-architecture.md#5-auth-and-multi-tenancy)). **Choose or create an organization**, such as "City of Example – Public Works". The first user becomes its admin and can invite colleagues.
3. **Activate.** When a signed-in user opens the page of an unowned unit, the backend reactivates the SIM with `PUT /v1/products/:product/sims/:iccid`, `action=reactivate` ([Cloud API](https://docs.particle.io/reference/cloud-apis/api/)) [S]. The unit connects within a few minutes [A]. Anyone with the URL can at worst wake a SIM, which costs one billable month. They can't take ownership.
4. **Presence check.** The page says "Hold the magnet against the logo on the unit". A reed switch wakes the firmware, which publishes a `presence` event (one data operation). Only if it arrives within 10 minutes does the organization become the owner. The device then moves from the `inventory` group to `field`.
5. **Location.** The browser's Geolocation API reads the phone's GPS (HTTPS and the user's permission needed). The customer confirms or drags the pin on a map. The Boron has no GNSS. The M404 does, but it shares the radio with the cellular modem ([M-SoM datasheet](https://docs.particle.io/reference/datasheets/m-series/msom-datasheet/)) [S], so it takes its fix while cellular is idle, and the backend checks the two locations agree to within about 100 m.
6. **Site details:** site name, road, posted speed limit, and direction names (the map shows an arrow for "towards the unit"; the customer picks "Northbound" or types a name). Then the mounting height, the distance from the lane, and the angle between the beam and the road. The OPS243 doesn't correct for cosine error (datasheet rev M in `docs/`) [S]: at 15° it reads 3.4 % low, so store the angle and correct in the cloud.
7. **Device settings** go into a device-scoped **Cloud-to-Device Ledger**: window length, direction invert, LED on or off, `study_active`. These Ledgers need Device OS 6.1.0 or later and are limited to 16 KB ([Ledger](https://docs.particle.io/getting-started/logic-ledger/ledger/)) [S]. The firmware already runs 6.4.1.
8. **Confirm.** The page shows "Connected", signal, battery %, the radar self-test result, and "Waiting for traffic…" until the first 15-minute report. For a test drive, the firmware can send one `live` event per vehicle for 10 minutes after setup, a few dozen data operations [E].
9. **A deployment record is created:** `(device, site, org, started_at)`. When a unit moves to a new site it starts a new deployment, so site histories never mix.

## 5. Activation and billing timing

| Event | Particle billing | Customer billing |
|---|---|---|
| Factory test (device comes online once) | The device becomes billable for that month. On Basic, "A product device isn't counted until it first comes online" ([device count, Basic](https://docs.particle.io/notes/device-count-basic)) [S]. No proration [S] | None |
| SIM deactivated at the end of the factory test | "Devices with deactivated SIM cards are not billable" ([Cloud API](https://docs.particle.io/reference/cloud-apis/api/)) [S]. The SIM must stay deactivated for the **whole** billing month [S] | None |
| In stock, in shipping | Not billable | None |
| Customer claims, and the SIM is reactivated | Billable from that month | The subscription starts here. The first year is included with the hardware |
| Subscription lapses (30-day grace) | SIM deactivated. Billable again only if reactivated | The data stays read-only for 12 months [A, policy choice] |

On Enterprise plans, devices become billable after a six-month manufacturing grace period whether or not they come online ([device count, Enterprise](https://docs.particle.io/notes/device-count-enterprise)) [S]. Ask Particle how this applies to a Professional contract.

**Shipping with an inactive SIM:** the firmware must back off. With no SIM it should retry every 15 minutes, then every hour after a day. Otherwise it drains the battery in the box. Better still, ship with a physical power switch off, or in the charger's ship mode if the Solar 2S supports one [A].

## 6. Transfer, resale and decommissioning

| Case | Flow |
|---|---|
| **Move to a new site** (same organization) | "End deployment" in the app, then remount and run steps 5–9 again. No claim needed |
| **Transfer to another organization** (for example a consultant handing over to a city) | The seller's admin presses "Transfer". This opens a 30-day transfer window and shows a one-time **transfer code** in the app. The buyer scans the unit's QR code, enters the transfer code and does the presence check. The seller's historical data stays with the seller unless they choose "include history" |
| **Resale without transfer** (the seller is gone) | The buyer contacts support with proof of purchase. Support releases the unit after a 14-day notice email to the old organization's admins |
| **Decommission** | The admin presses "Retire unit". The deployment closes, the SIM is deactivated (so it isn't billable the next month) and the unit moves to the `retired` group. Data is kept according to the retention policy. At end of life, remove it from the product and release the SIM with `DELETE /v1/products/:product/sims/:iccid` [S] |
| **RMA** | The SIM is deactivated and the unit moves to the `rma` group. After refurbishment and a new factory test, it gets a **new claim ID and a new label** |

## 7. Abuse cases

| Threat | What could happen | Defence |
|---|---|---|
| Someone photographs or guesses a QR URL | They try to claim the unit | The URL carries no rights. A claim needs the presence check at the unit, and an owned unit needs a transfer code. The label is inside the lid |
| Stolen unit | The thief can't claim it: it's already owned, and a transfer needs the owner's code | GNSS movement alert with the M404 (alert if it moves more than 200 m from the site). "Report stolen" in the app sets the Ledger so the radar stops. The serial is flagged at the factory and in support |
| A former employee keeps access | Data leak | Organization admins remove members. Sessions are revoked through Cognito. Per-organization API keys can be rotated |
| Enumerating claim IDs | Listing units or their status | About 60 bits of randomness, and rate limits per IP and per account. The page shows nothing about another organization's unit beyond "already registered" |
| Spoofed device data | Forged reports | Data comes only through Particle (device keys + DTLS) and then a private SQS queue. Nothing on the public internet can post as a device |
| Disputed ownership (reseller sales, second-hand units) | Two parties claim the same unit | Link orders to serials at checkout. Resale flow above, with support's 14-day release |

## 8. Firmware changes this flow needs

Read settings from the Cloud-to-Device Ledger and keep the last values while offline. Publish a `presence` event on a magnet tap (at most one a minute). Include the radar self-test (the `??` version reply, and whether readings arrive) in the first event after boot. Back off when there's no SIM. On the M404, add a GNSS fix at boot and once a day as an optional `loc` key. Move to 15-minute windows, with a short "live" mode after setup.
