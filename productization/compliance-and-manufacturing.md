# Compliance and manufacturing

Sources were checked on 2026-12-04. Labels: **[S]** sourced, **[E]** estimate, **[A]** assumption. This isn't legal or regulatory advice. Confirm the certification plan with an accredited test lab.

## Cellular module choice

| Module | Lifecycle | Modem | GNSS | FCC ID | Price (single) | Notes |
|---|---|---|---|---|---|---|
| **BRN404X Boron** (today) | Kit and tray-of-50 only: "The individual board SKU is discontinued" ([community, 2026-01-20](https://community.particle.io/t/is-the-brn404x-not-available/70926)). The [cellular overview](https://docs.particle.io/getting-started/hardware/cellular-overview/) says Deprecated and DigiKey says obsolete, while the [datasheet](https://docs.particle.io/reference/datasheets/b-series/brn404x-datasheet/) still says GA for kit and tray [S] | u-blox SARA-R510S, LTE Cat-M1, North America | No | 2AEMI-BRN404X [S] | $58–76 at distributors [S] | Fine for the pilot. Don't base production on it |
| **B404X B-SoM** | GA [S] | SARA-R510S, LTE Cat-M1 | No | 2AEMI-B404X [S] | $45.95 [S] | Same modem and MCU family as the Boron, so the smallest firmware port. Needs 3.6–4.2 V on VCC and its own 3.3 V at 150 mA or more (500 mA recommended) ([datasheet](https://docs.particle.io/reference/datasheets/b-series/b404x-datasheet/)) [S] |
| **M404 M-SoM** (recommended) | GA [S] | Quectel BG95-M5, LTE Cat-M1 (plus 2G, which you won't use in the US) | Yes. Library available, shares the radio with cellular | 2AEMI-M404 [S] | $54.95–55.95 list [S] | Wi-Fi and BLE on board, not needed. 3.3 V needs 500 mA or more. HIBERNATE draws 44 µA. Rated −20 to +70 °C ([datasheet](https://docs.particle.io/reference/datasheets/m-series/msom-datasheet/)) [S]. Separate platform (35), so a separate Particle product. "Recertification is typically required when migrating" ([migration guide](https://docs.particle.io/hardware/migration-guides/msom-boron-migration-guide/)) [S] |
| M635 (satellite NTN) | "In development" [S] | BG95-S5 + NTN | — | — | — | Watch it for rural trail sites with no LTE-M |

Particle's lifecycle policy: 1 year from Deprecation to Last Buy, 2 years to Last Ship, 3 years to End of Support ([lifecycle status](https://docs.particle.io/reference/product-lifecycle/product-lifecycle-policy-status/)) [S]. I found no dated last-buy notice for the BRN404X.

**Recommendation: M404 on your own carrier board**, with the board's power designed to M-SoM limits so a B404X also fits. GNSS gives the unit its own location and theft detection, it's the current-generation platform with the longest lifecycle runway [A], and it costs only about $9 more than the B404X.

If the firmware port is the deciding cost, B404X is a safe second choice. Either way the carrier board replaces the Boron's on-board power supply, USB connector and LED, which the SoMs don't have.

**Temperature check:** the M-SoM is rated to −20 °C [S]. Minnesota winter nights go below that. Ask Particle for extended-temperature data, or plan for the unit to shut down and recover cleanly in extreme cold [A].

## Certifications

### United States (FCC)

| Item | What's inherited | What your product still needs |
|---|---|---|
| Cellular transmitter | Particle's modular grant (2AEMI-M404 / -B404X). You keep it only if you use the same antenna type with equal or lower gain on every band (FCC 15.204). Particle "highly recommend[s] using the standard Particle antenna" ([certification guide](https://docs.particle.io/hardware/certification/certification/)) [S] | "Contains FCC ID: 2AEMI-M404" on the label [A, standard modular practice]. Keep the antenna as specified |
| Radar transmitter | OPS243-A: OmniPreSense's modular approval. Its filing appears under FCC ID **2ALLL243A** on fcc.report [S, inferred from the filing URL, not from the grant itself]. A sibling product, the OPS242-A, was tested to **47 CFR 15.245** [S]. OPS243-C: the datasheet in `docs/` (rev M) says "FCC/IC modular approval (OPS243-C pending)" [S]. I couldn't confirm a grant | Ask OmniPreSense for the grant certificates and integration instructions. If the -C has no grant, choose the -A, which the firmware can use because it ignores range data |
| Two transmitters in one box | — | Particle says that if you add radio modules, "you product will also need to undergo intentional radiator testing", at about **$20,000–30,000 and 4–8 weeks** [S]. In practice, ask the lab whether a co-location and RF-exposure assessment is enough, with no simultaneous-transmission testing. It may be, given 24 GHz low power and LTE-M at 20 cm or more [A] |
| Whole product as an unintentional radiator | Nothing. "Almost all products will require unintentional radiator certification" [S] | FCC Part 15 Subpart B testing at a lab, then an SDoC (Supplier's Declaration of Conformity): about $5–10K [A]. Do an EMC pre-scan first. The CN3722 and the 5 V converter switch, so lay them out carefully |

### Canada (ISED)

- Modules: IC 20127-B404X [S]. For the M404, the datasheet prints "20127-M504", which looks like a typo [S]. Confirm it.
- Host: ICES-003 (the unintentional-radiator rules) and IC labelling [A].
- Leave Canada out of the launch unless a customer asks for it.

### Cellular network approval

- **PTCRB** (the industry certification for cellular devices): BRN404X and B404X datasheets say "removed PTCRB" in later revisions [S]. Particle: "EtherSIM devices are not PTCRB certified as it is not necessary for these devices" [S].
- **Carriers:** the datasheets list AT&T, T-Mobile and Verizon as compatible in the US. The Boron datasheet marks Verizon "enterprise plans only" [S].
- **Unverified:** whether your end product needs its own AT&T or Verizon approval when it uses Particle's EtherSIM and an unchanged module and antenna. Ask Particle sales in writing before launch.

### Accuracy claim

The OPS243 datasheet claims speed accuracy within ±1 mph and notes there is no cosine correction [S]. Market the unit for surveys only, not enforcement.

## Enclosure and mounting

- **Ingress:** IP66 (powerful water jets) at least, IP67 (temporary immersion) preferred, per IEC 60529. US buyers may ask for "NEMA 4X" [A]. UV-stabilised polycarbonate or ASA, with an ePTFE vent membrane against condensation.
- **Radar window:** the datasheet says the module "can easily be placed behind plastic enclosures" [S]. Aim for a window about λ/2 thick in the material, roughly 3.5–4 mm of polycarbonate at 24 GHz [E, εr ≈ 2.9], and measure the loss.
- **Temperature:** radar −40 to +85 °C [S]; M-SoM −20 to +70 °C [S]; Li-ion charging typically 0–45 °C [A, check the EVE 35V datasheet]. Put the battery in the warmest spot, behind the panel.
- **Vandalism and mounting:** IK08 or better, tamper-resistant screws, a lockable bracket [A]. Stainless bands for 50–100 mm round poles and U-channel sign posts, with tilt and swivel and a sight notch for the beam angle. The 20 W panel goes on the same bracket at 60° or more to shed snow; check the wind load.

## Battery transport

- **UN 38.3** (the UN test series for lithium batteries) applies to each cell type **and each battery design** [A, UN Manual of Tests and Criteria §38.3]. EVE should supply the cell test summary. Your assembled pack needs its own test, at about $5–15K [A].
- Ship as **UN3481** (lithium-ion batteries contained in or packed with equipment) [A]. The 2S3P pack (75.6 Wh) is under the 100 Wh limit for the lighter air rules (IATA PI 966/967, Section II); 2S4P (100.8 Wh) would be over [E/A].
- State-of-charge limits for UN3481 have been tightening. Check the current IATA DGR edition and your carrier's rules [A].
- If municipal buyers ask, consider IEC 62133-2 (battery safety) and IEC/UL 62368-1 (equipment safety) later [A].

## Manufacturing

- **Pilot (10–25 units):** BRN404X + Solar 2S boards and a hand-made harness, with packs assembled in-house and shipped by ground only.
- **Production (100+):** carrier PCBA from a contract manufacturer with the M404 in the M.2 socket; packs from a pack assembler with UN 38.3 and protection; box build in-house until volume justifies moving it to the manufacturer.
- **Particle:** import the Device IDs from the tray email into the product. Billing starts on first connection [S].

Flash over SWD or USB before the unit first connects, so cloud billing doesn't start early ([introduction to products](https://docs.particle.io/getting-started/products/introduction-to-products/)) [S]. On the M-SoM, SWD stops working once user firmware boots, because the pins are shared [S]: program first, or use USB DFU (the bootloader's USB update mode).

## Factory test (about 10 minutes per unit [E])

1. **Program** Device OS and the product firmware, and log the versions.
2. **Power:** rails; sleep and active current against limits; the MAX17261 answers at 0x36; pack voltage; the charger charges from a bench supply standing in for the panel.
3. **Radar self-test:** the load switch powers it; the `??` version reply arrives within 2.5 s; `US` is accepted; a known Doppler target reads within ±1 mph in both directions. For the target, use a K-band police calibration tuning fork (made for 24.150 GHz) or a motor-driven reflector at a fixed speed [A: check that a fork registers on the OPS243].
4. **Inputs and LED:** reed switch or button, RGB LED.
5. **Cloud:** the unit connects (log the time to connect and the signal) and publishes `factory_test` with its serial, firmware and radar versions, battery and signal. The station must see it on the product event stream within 3 minutes. The unit is now billable for this month [S].
6. **GNSS (M404):** a fix, or carrier-to-noise above a threshold from a GNSS repeater in the booth.
7. **Close-out:** deactivate the SIM through the API [S]; move to the `inventory` group; generate the claim ID and print the labels; save the record (Device ID, serial, ICCID, results, claim ID); set the pack to storage charge; switch to ship mode.

## Labels

| Label | Where | Content |
|---|---|---|
| Rating label | Outside, under the mount | "Street Ops", model, serial, "Contains FCC ID: 2AEMI-M404", radar FCC ID, IC numbers, FCC Part 15 statement (or in the manual if space is short), battery chemistry and Wh, manufacturer |
| Claim QR | Inside the lid and on the quick-start card | `https://street-ops.com/s/<claim-id>`, with the serial printed as text (see [setup-and-onboarding.md](setup-and-onboarding.md#3-what-the-qr-code-holds)) |
| Carton | Outside | Lithium-battery mark if the shipping mode needs it [A]. Serial barcode |
| Particle's data-matrix sticker | Leave it covered inside | It holds a "mobile secret" [S] |

## Privacy

- The device measures **speed, direction and (on the -C) range only**. There's no camera, no licence-plate reading and no phone or Bluetooth scanning. Say this plainly on the product page, because it's a selling point with residents and councils.
- **Per-vehicle records** (time + speed) carry no identity. On a very quiet road, a timestamped record could still be matched to a resident's known routine [E]. Let customers turn off per-vehicle lists and keep only aggregates.
- **Personal data you do hold:** customer users' names and emails, and site locations. Store it in a US region and encrypt it at rest.
- **Draft data terms** (a lawyer should write the real terms and data processing agreement): the customer owns its survey data; you process it to run the service and may use de-identified aggregates to improve the product, with an opt-out; CSV export at any time; after cancellation, 12 months read-only, then deletion, with a full export on request; no sale of data; public-records requests are the customer's to answer.
- Expect municipal security questionnaires. Keep a short security summary ready at `street-ops.com/security`, based on [cloud-architecture.md](cloud-architecture.md#10-security).

## Warranty and support [A]

- **Warranty:** 2 years on electronics and enclosure; battery 1 year (or 70 % capacity at 2 years); the panel maker's warranty passed through. Excludes vandalism, lightning, wrong mounting and opened battery compartments.
- **Support:** email and a knowledge base, plus remote diagnostics in the app (battery trend, signal, last report, radar self-test, firmware). Advance replacement for subscribers, using the RMA flow in [setup-and-onboarding.md](setup-and-onboarding.md#6-transfer-resale-and-decommissioning).
- **Before the sale:** check LTE-M coverage at the customer's sites on carrier maps, and offer a returns window for sites with no signal.
- **Cloud:** target 99.5 % monthly availability for the web app and API, with no guarantee on cellular coverage.
