# Costs and pricing

Sources were checked on 2026-12-04. Labels: **[S]** sourced, **[E]** estimate from the working shown, **[A]** assumption. Every price without a source is an assumption: get quotes.

## Energy budget

### Loads

| Load | Power | Wh/day | Basis |
|---|---|---|---|
| OPS243 radar, continuous | 1.5 W (owner's measurement). The datasheet says 1.7 W at full power, 0.8 W idle with RF off | 36.0 (40.8 at 1.7 W) | `docs/OmniPreSense_OPS243_Datasheet_OPS-DS-003-M.pdf` [S] |
| Cellular module, connected, with 4 publishes an hour, plus the MCU and LED | about 0.15 W | 3.6 | BRN404X: 17.9 mA connected idle, 63.9 mA transmitting ([datasheet](https://docs.particle.io/reference/datasheets/b-series/brn404x-datasheet/)) [S]. The 0.15 W total is [E] |
| **Total at the 5 V rail** | 1.65 W | **39.6** | |
| Solar 2S 5 V converter losses (90 % efficiency) | | 44 Wh/day from the pack | [A] |
| Charging losses: MPPT and cells (85 %) | | **52 Wh/day needed from the panel** | [A] |

### Sun in a northern US December

These figures are from PVGIS-ERA5 monthly irradiation, 2005–2023, for a south-facing panel tilted 60°. I queried them from the JRC PVGIS API (`re.jrc.ec.europa.eu/api/v5_3/MRcalc`) on 2026-12-04 [S].

PSH means peak sun hours: kWh/m²/day, which equals hours of full 1,000 W/m² sun. ERA5 is a weather-model reanalysis and may read high in winter [A]. NREL's PVWatts and redbook servers didn't respond from here, so I couldn't cross-check against them.

| City | December mean PSH | Worst December (19 years) | Vertical panel, mean |
|---|---|---|---|
| Minneapolis | 3.13 | 2.33 | 2.99 |
| Boston | 3.54 | 2.78 | — |
| Seattle | 1.88 | 1.22 | 1.81 |

### Panel size for continuous radar

Panel watts = 52 Wh ÷ (PSH × 0.75). The 0.75 derate covers dirt, snow, aiming, temperature and wiring [A].

| City | Mean December | Worst December |
|---|---|---|
| Boston | 20 W | 25 W |
| Minneapolis | 22 W | 30 W |
| Seattle | 37 W | 57 W |

**The charger is the cap.** The CN3722 limits the charge current to 1.54 A, about 12 W into an 8.4 V pack. On a clear December day the charger can take in roughly 12 W × 4–5 hours = 50–60 Wh [E], whatever the panel size.

So with continuous radar the unit **only breaks even on clear days**. It loses charge on every cloudy day, which in the Pacific Northwest is most days.

### Battery autonomy with no sun

The 2S2P EVE INR18650-35V pack is 4 × 3.5 Ah × 3.6 V = **50.4 Wh** nominal. About 45 Wh is usable above the 6.0 V cut-off [A].

| Operating policy | Load from the pack | Days with no sun |
|---|---|---|
| Continuous radar | 44 Wh/day | **1.0** |
| Today's firmware: normal mode down to 50 %, then low mode (1 minute of radar in 6, cellular reconnects each cycle) | 44 Wh/day, then about 8.9 Wh/day [E] | 0.5 + 2.5 = **3.0**, of which only half a day is full counting |
| Radar in Hibernate or duty cycle at about 0.3 W average (the datasheet claims 100–300 mW), cellular as now | about 12 Wh/day [E] | 3.75 (50 Wh) / **5.7 (2S3P, 75.6 Wh)** |

Low-mode working: (1.9 W × 1 min + 0.02 W × 5 min) ÷ 6 = 0.33 W. That's 8 Wh/day at 5 V, or 8.9 Wh/day from the pack.

### Recommendations

1. **Test radar duty cycling first.** Hibernate mode wakes every 1 s by default (programmable) and stays awake while a target is in view (datasheet) [S]. Compare its counts with continuous counting on a real road. If it misses fewer than 1–2 % of vehicles, the power problem goes away: at 0.45 W total, a **20 W panel and a 2S3P pack** give 5–6 days of autonomy, and an average December day is energy-positive even in Seattle (14 Wh ÷ (1.88 × 0.75) ≈ 10 W of panel needed).
2. **2S3P (75.6 Wh), not 2S4P.** 2S4P is 8 × 12.6 Wh = 100.8 Wh, just over the 100 Wh line that changes air-shipping rules ([compliance](compliance-and-manufacturing.md#battery-transport)).
3. **Low mode:** listen 1 minute in 6 without reconnecting the modem each time, and publish every third cycle. Reconnecting is a large share of low-mode energy [E].
4. **Report coverage**, so a customer never mistakes a sampled estimate for a count.
5. **Cold:** confirm whether the Solar 2S stops charging below 0 °C (see the README risks).

## Bill of materials (per unit, at about 100 units)

| Item | Unit cost | Basis |
|---|---|---|
| Radar: OPS243-A-CW-RP (recommended) | $190 | $219–229 retail (Robotshop, Acroname). LCSC shows $183.63 at 200+ ([LCSC](https://lcsc.com/product-detail/Modules_OmniPreSense-OPS243-A-CW-RP_C20587963.html)) [S]. $190 at 100 units is [E] |
| (alternative) OPS243-C-FC-RP | $230 | $244–249 retail (Mouser, Acroname, from search results) [S]. Volume price [E] |
| Cellular module: M404 M-SoM | $55 | Particle store list price of $54.95–55.95, from search snippets [S]. B404X is $45.95 [S]. The BRN404X Boron is $58–76 at distributors [S] |
| Cellular and GNSS antennas | $8 | [A] |
| Carrier PCBA: Solar 2S circuit, SoM socket, radar load switch, reed switch, connectors | $45 | [A] |
| Battery: 2S3P EVE INR18650-35V, protection, harness | $40 | [A] |
| Solar panel, 20 W monocrystalline, with bracket | $45 | [A] |
| Enclosure: IP66/67 UV-stable polycarbonate, radar window, vent, glands | $40 | [A] |
| Pole mount: band clamps, tilt bracket, tamper screws | $30 | [A] |
| Cables, labels, quick-start card, box | $12 | [A] |
| Assembly and factory test, about 0.75 h | $35 | [A] |
| **Total** | **about $540** (range $450–650) | [E] |

The pilot BOM on the BRN404X with an off-the-shelf enclosure is about the same. The Boron costs a little more than the SoM and needs no carrier, but hand assembly takes longer [E].

## Recurring costs per device

### Particle

| Plan | Price | Included | Source |
|---|---|---|---|
| Free | $0 | Up to 100 devices, 100K data operations a month, 100 MB of cellular data pooled. When the limit is exceeded, data operations stop and SIMs pause until the month ends | [Pricing](https://www.particle.io/pricing/), [data operations](https://docs.particle.io/getting-started/billing/data-operations/) [S] |
| Basic | $299/month per block | 100 devices, 720K data operations and 540 MB per block. Extra blocks are billed at the start of the next month | Same [S] |
| Plus | $599/month per block | 100 devices, 5M data operations per block | [Pricing](https://www.particle.io/pricing/) [S] |
| Professional / Enterprise | Custom | Annual pooling, discounted Basic or Plus packages | Same [S] |

A publish uses one data operation per 1,024 bytes. OTA updates, webhooks and Particle API calls don't count ([billing intro](https://docs.particle.io/getting-started/cloud/introduction/)) [S].

| Window | Data operations per device per month | Devices on the Free plan | Basic: devices per block (ops allow / device limit) | Basic cost per device, full block |
|---|---|---|---|---|
| 5 min (today) | 8,640 | 11 | 83 / 100. **Ops run out first** | $3.60 |
| 15 min (recommended) | 2,880 | 34 | 250 / 100 | **$2.99** |

At 15 minutes, cellular data is about 2–3 MB per device per month, within the 5.4 MB per device that a block includes [E: about 450 bytes per event including protocol overhead, plus keepalives, both assumed].

**The block step:** once you pass about 30 devices you need Basic, and the first block costs $299 whether you have 31 devices or 100. At 31 devices that's $9.65 per device.

### Cloud hosting

See [cloud-architecture.md](cloud-architecture.md#worked-costs-e-from-the-sourced-unit-prices).

- 100 devices: about $50 a month, which is **$0.50 per device**.
- 1,000 devices: about $60–110 a month, which is **$0.06–0.11 per device**.

### Total recurring cost per device

| Fleet size | Particle | Cloud | Support and payment fees [A] | Total per month |
|---|---|---|---|---|
| 30 (Free plan) | $0 | $1.70 | $1.00 | **about $2.70** |
| 100 | $2.99 | $0.50 | $1.00 | **about $4.50** |
| 1,000 | $2.99 (less with a Professional contract [A]) | $0.10 | $0.75 | **about $3.85** |

## Pricing models

What buyers pay elsewhere:

- One incumbent radar speed-survey unit, the Houston Radar Armadillo Tracker, listed at **$3,450**. Its 5 W solar kit was **$685** and GPS tagging **$385**, on a 2022 Washington State contract ([WA DES price sheet](https://apps.des.wa.gov/contracting/04616p.HoustonRadar_06-2022.pdf)) [S]. That's dated and only one data point.
- Your edge: solar and cellular built in, a hosted web app, no site visits to collect data.

| Model | Price (proposal) | Good for | Notes |
|---|---|---|---|
| **A. Buy + subscription** (recommended to start) | $1,395 per unit, including 12 months of service, then **$240 a year** | Cities, engineering firms | Fits purchase orders and annual invoices. Works without the subscription only as "no data", so be clear about that on the sales page |
| B. Lease | $79 a month all-in, 24-month minimum | HOAs, park districts | Hardware stays yours. Needs capital |
| C. Study rental | $395 per 2-week study, shipping both ways included | One-off HOA requests | Logistics heavy. Use returned units for refurbishment |
| Add-on: Pro data | +$10 a month per unit | Consultants | API keys, alerts, multi-site dashboards, bulk export |

## Break-even (model A)

### Per unit at $1,395 [E/A]

| Item | Amount |
|---|---|
| Price | $1,395 |
| Hardware COGS | −$540 |
| Shipping and packaging | −$45 |
| Payment and channel fees (5 %) | −$70 |
| Warranty reserve (5 %) | −$70 |
| First-year service (12 × $4.50) | −$54 |
| **Contribution per unit in year 1** | **about $616** |
| Renewal: $240 − $54 service − $10 fees | **about $176 a year** |

### One-off costs [A]

| Item | Cost |
|---|---|
| Carrier board design and two spins | $10–15K |
| Enclosure and mount: off-the-shelf box, machined window and bracket | $5–10K |
| EMC pre-scan, then FCC Part 15B / ICES-003 | $5–10K |
| Intentional-radiator testing, only if needed: $20–30K per [Particle](https://docs.particle.io/hardware/certification/certification/) [S] | not in the total |
| UN 38.3 testing of the battery pack | $5–15K |
| Factory test fixture | $3–8K |
| Web app and cloud, if contracted out | $20–40K |
| **Total** | **about $48–98K, midpoint about $70K** |

### Fixed running costs [A]

| Item | $/month |
|---|---|
| Particle Basic block | 299 |
| Cloud | 50 |
| Tools, domain, email | 50 |
| Product liability insurance | about 300 |
| **Total** | **about $700 a month, $8.4K a year** |

### Break-even

| Price | Units to break even in year 1 |
|---|---|
| $1,395 | ($70K + $8.4K) ÷ $616 ≈ **127** |
| $1,095 | ≈ 230 |
| $1,695 | ≈ 90 |

Renewals then add about $176 per installed unit per year. That covers the fixed running costs once about 50 units are renewing.

## What to verify next

- Volume quotes:
  - OmniPreSense, for 100 and 500 units of both the A and C variants;
  - Particle, for the M404 tray price and Professional plan terms.
- The measured average power of a duty-cycled radar, and the counting error that comes with it.
- Winter energy logged on a real pole. The fuel gauge already reports `b` and `mv` in each event.
