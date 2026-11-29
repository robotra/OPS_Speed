# OPS_Speed

A vehicle speed logger: an OmniPreSense **OPS243** radar sends speeds over UART to a
**Particle Boron**. The Boron publishes them to the Particle Cloud as `speed_batch_json`,
and a webhook forwards them to a Node-RED dashboard.

## Layout

| Path | What it is |
|---|---|
| [`OPS_Particle/`](OPS_Particle/) | Boron firmware, a Particle Workbench project. The source is [`src/OPS_Particle.cpp`](OPS_Particle/src/OPS_Particle.cpp) |
| [`.github/workflows/main.yaml`](.github/workflows/main.yaml) | GitHub Actions: compiles `OPS_Particle/` for the Boron on push to `main` and uploads the firmware as an artifact |
| [`docs/`](docs/) | Datasheets and notes |
| ├ [`OmniPreSense_OPS243_Datasheet_OPS-DS-003-M.pdf`](docs/OmniPreSense_OPS243_Datasheet_OPS-DS-003-M.pdf) | OPS243 datasheet, rev M: pinout, power, Hibernate mode |
| ├ [`OmniPreSense_AN-014-C_UART_and_Arduino_Support.pdf`](docs/OmniPreSense_AN-014-C_UART_and_Arduino_Support.pdf) | App note AN-014 rev C: UART settings and Arduino examples |
| └ [`particle_boron_nodered_uart_guide.md`](docs/particle_boron_nodered_uart_guide.md) | General Boron → Node-RED guide (see the note below) |
| [`reference/fogsensor_code.ino`](reference/fogsensor_code.ino) | Older Particle sketch that the connect/sleep state machine was copied from. Reference only; not built |

## Related projects (sibling folders)

- `../OPS-node-red/`: Node-RED dashboard flow that receives the webhook
- `../Solar2S/`: solar 2S charger board and its fuel-gauge library, a possible power supply

## Wiring

The table of OPS243 J3 pins is in
[`docs/particle_boron_nodered_uart_guide.md`](docs/particle_boron_nodered_uart_guide.md#2-hardware-wiring).
In short: J3 pin 9 to a **5–24 V** supply, not the Boron's 3V3. Pin 10 to GND, pin 7 (TxD) to
the Boron's RX/D10, and pin 6 (RxD) to the Boron's TX/D9. The UART lines are 3.3 V.
