# Cloud architecture

Sources were checked on 2026-12-04. Labels: **[S]** sourced, **[E]** estimate, **[A]** assumption. Prices are for AWS US East (N. Virginia).

## 1. Starting point

Today the `api/` service is single-tenant FastAPI + SQLite with one API key. It reads the Particle event stream with one account token (SSE, server-sent events: a long-lived HTTP connection that streams events) and also accepts `POST /api/v1/ingest`. It deduplicates on `UNIQUE (device_id, published_ms)` and computes per-direction n, per-hour rate, p50, p85, max and 5-mph histograms in `stats.py`. That parsing and statistics code is the valuable part, and it should survive.

The load is small. 1,000 devices at 15-minute windows send about 1.1 events a second: 2.9 million rows a month, about 1.7 GB at roughly 600 bytes per row including the raw JSON [E]. Today's 5-minute windows triple that.

## 2. How events leave Particle

| Option | How it works | Verdict |
|---|---|---|
| **SSE stream** (today) | Your server holds a connection to Particle's event stream | Fine for one site. Events during a reconnect are lost |
| **Product webhook** | Particle sends an HTTPS POST for each event. It waits up to 20 s for a response. If your server keeps returning errors, Particle throttles it and retries skipped events "after 30 seconds and 1 minute before being dropped". "Events, and therefore webhooks, do not have guaranteed end-to-end delivery", and an event can be delivered twice ([webhooks](https://docs.particle.io/reference/cloud-apis/webhooks/)) [S] | Good for the pilot. Your server must stay up |
| **Particle → AWS SQS integration** | Particle documents ready-made AWS targets: Lambda through API Gateway, DynamoDB, S3 through Firehose, and **SQS**. The SQS one needs a queue URL and an access key limited to `sqs:SendMessage` ([AWS integrations](https://docs.particle.io/integrations/integrations/aws/)) [S]. SQS is AWS's managed message queue: messages wait there until a worker takes them | **Recommended for production.** Your database or API can be down for hours without losing events. One minimal-permission key |
| **AWS IoT Core** | The device connects straight to AWS over MQTT | No. It duplicates Particle and loses its OTA, SIM handling and Ledger |
| **Particle Logic** | JavaScript in Particle's cloud, triggered by events or a schedule. No outbound HTTP, no state between runs ([Logic](https://docs.particle.io/getting-started/logic-ledger/logic/)) [S] | Not needed now |

Dedup stays as it is: the `(device_id, published_at)` unique key absorbs Particle's at-least-once delivery and SQS's own at-least-once delivery.

## 3. Where the app and the data live

| Option | Monthly cost, 100 / 1,000 devices | Fit |
|---|---|---|
| **A. Keep SQLite on one server** | about $5–12 / not suitable [E] | Fine for the pilot. One writer, no failover, and multi-tenant queries get awkward |
| **B. FastAPI container + managed PostgreSQL** (recommended) | about $50 / about $60–110 [E, worked below] | Reuses `store.py` and `stats.py` almost unchanged. SQL suits time buckets, percentiles and multi-tenant joins. One process to run |
| **C. Serverless: API Gateway + Lambda + DynamoDB** | about $2 / about $8 at 15-minute windows; about $5 / about $20 at 5-minute windows [E] | Cheapest at rest, but a rewrite. DynamoDB (a key-value database) needs rollups computed in advance for every interval and filter. Lambda inside a VPC, to reach RDS, brings NAT-gateway costs and connection-pool problems |
| **D. Supabase** (hosted Postgres + auth + storage) | Pro from $25/month: 8 GB disk, 100,000 monthly active users included, $0.125 per extra GB ([pricing](https://supabase.com/pricing)) [S] | A good alternative if you'd rather not run anything on AWS. You still host the ingest worker somewhere |
| **Timestream** (AWS time-series database) | n/a | Timestream for LiveAnalytics stopped accepting new customers on 2025-06-20 ([AWS](https://docs.aws.amazon.com/timestream/latest/developerguide/AmazonTimestreamForLiveAnalytics-availability-change.html)) [S]. Excluded |

### Worked costs [E, from the sourced unit prices]

Unit prices:

- API Gateway HTTP APIs: $1.00 per million requests ([pricing](https://aws.amazon.com/api-gateway/pricing/)) [S].
- Lambda: $0.20 per million requests, plus $0.0000166667 per GB-second, with 1M requests and 400K GB-seconds free each month ([pricing](https://aws.amazon.com/lambda/pricing/)) [S].
- DynamoDB on-demand: $0.625 per million writes, $0.125 per million reads, $0.25 per GB-month ([pricing](https://aws.amazon.com/dynamodb/pricing/on-demand/)) [S].
- RDS PostgreSQL db.t4g.micro: $0.016 an hour (about $11.70 a month). db.t4g.small: $0.032 an hour (about $23.40 a month) ([Vantage: micro](https://instances.vantage.sh/aws/rds/db.t4g.micro), [small](https://instances.vantage.sh/aws/rds/db.t4g.small)) [S, secondary source; engine and AZ not broken out].
- Lightsail: $12 a month for a 2 GB instance. Managed databases cost $15 a month (1 GB RAM, 40 GB SSD) or $30 (2 GB, 80 GB) ([pricing](https://aws.amazon.com/lightsail/pricing/)) [S].
- SQS: 1M requests a month free ([pricing](https://aws.amazon.com/sqs/pricing/)) [S]. Beyond that, $0.40 per million [A: the price table didn't render when fetched].

**Option B, 100 devices (pilot and launch):**

| Item | $/month |
|---|---|
| Lightsail 2 GB instance (Docker: API, ingest worker, Caddy for TLS) | 12 |
| Lightsail managed database, 2 GB / 80 GB. The $15 plan has no encryption at rest, so don't use it for customer data | 30 |
| SQS: 288K events × 3 requests (send, receive, delete), within the free tier | 0 |
| S3 backups and archive, Route 53 DNS, email (SES) | about 5 [E] |
| Cognito, under 10,000 monthly active users (Lite or Essentials free tier, [pricing](https://aws.amazon.com/cognito/pricing/)) [S] | 0 |
| **Total** | **about 47–50** |

**Option B, 1,000 devices:** about $60–110. That's one or two $12 Lightsail instances, the database at $30 (or $60 with high availability), about $3 for SQS (8.6M requests) and about $10 for storage and the rest. Beyond that, move to RDS + ECS Fargate (managed containers) for a standby database and rolling deploys.

**Option C, 1,000 devices at 15-minute windows:** API Gateway 2.9M requests × $1/M = $2.90. Lambda 2.9M × $0.20/M = $0.58, with compute inside the free tier. DynamoDB about 5.8M writes (item + rollup) × $0.625/M = $3.63, with storage under the 25 GB free tier in year 1. Total **about $7–8**.

Option C saves $50–100 a month at 1,000 devices. In exchange you rewrite the parsing, statistics and summary code, take on a harder query model and learn more AWS concepts. At this scale, engineering time costs more than hosting.

## 4. Recommendation

**Option B on AWS, with SQS ingest:**

1. **Pilot:** point a product webhook at `https://api.street-ops.com/ingest/particle` (today's `/api/v1/ingest`, renamed), protected by a secret header. Switch SQLite to Postgres.
2. **Launch:** use the Particle → SQS integration and a worker that long-polls the queue and calls the existing `store_event()`. Keep the webhook route as a fallback.
3. **Host:** Lightsail at first, which has flat prices and is simple to run. Move to RDS PostgreSQL and ECS Fargate once a customer contract needs high availability or you pass about 1,000 devices.
4. **Web front end:** the customer dashboard at `app.street-ops.com`, either a static single-page app on S3 and CloudFront or server-rendered pages from FastAPI. Node-RED stays a bench tool.
5. **Hostnames:** `street-ops.com` for marketing and the QR landing page (`/s/<claim-id>`), `app.street-ops.com` for the dashboard, `api.street-ops.com` for the customer API (today's `api/`, under `/v1/…`) and webhook ingest (`/ingest/particle`).

## 5. Auth and multi-tenancy

**Tenancy model** (in Postgres):

```
organizations ─┬─ memberships (user_id, role: admin | member | viewer)
               ├─ sites (name, lat, lon, speed_limit, dir_in_name, dir_out_name, beam_angle_deg)
               ├─ deployments (site_id, device_id, started_at, ended_at)
               └─ api_keys (hash, scopes, last_used)
devices (device_id, serial, iccid, claim_id, org_id, state)
reports / vehicles (as today, plus deployment_id)
```

- Every query filters on `org_id`. Add PostgreSQL **row-level security** (RLS: the database itself refuses rows from another tenant) as a second guard.
- **Identity:** use **Amazon Cognito** (Essentials tier) only for sign-in, password reset, MFA and Google or Microsoft sign-in. Pricing: 10,000 monthly active users free, then $0.015 each ([pricing](https://aws.amazon.com/cognito/pricing/)) [S]. Organizations and roles live in your own tables, so you don't pay per organization.
- **Clerk** is the better developer experience, with ready-made organization screens: free up to 50,000 retained users and 100 organizations per app, then a $100/month add-on plus about $1 per organization ([pricing](https://clerk.com/pricing)) [S]. Auth0 wasn't priced for this plan.
- **Per-customer API keys** on `api.street-ops.com`: created by organization admins, shown once, stored hashed, scoped (`read:data`, `read:sites`), sent in the `X-API-Key` header as today, and rate-limited per key.

## 6. How the existing API evolves

| Today | Product |
|---|---|
| `/devices` | `/sites`, `/sites/{id}`, `/devices` (organization-scoped, with status: battery, signal, last report, firmware) |
| `/reports`, `/reports.csv`, `/reports/{id}` | Same, filtered by `site_id`, `deployment_id` and time. Organization-scoped |
| `/vehicles`, `/vehicles.csv` | Same. Speeds corrected for cosine error using the site's beam angle, with the raw value kept |
| `/summary?interval=…` | Same intervals plus `15m`, the standard count interval. Each bucket gets a `coverage` field: listening seconds ÷ bucket seconds. Low-mode buckets then show up as sampled estimates, not counts |
| `POST /ingest` | `POST https://api.street-ops.com/ingest/particle`, for the webhook with a secret header. The SQS worker calls the same `store_event()` internally |
| (new) `/studies` | A named date range on a site → PDF/CSV report: volumes by hour and direction, p50/p85, % over the limit, histogram |
| (new) `/claim`, `/transfer`, `/deployments` | The onboarding flows ([setup-and-onboarding.md](setup-and-onboarding.md)) |

The firmware publishes 5-mph histograms, so percentiles over several windows are interpolated to about ±2 mph (`stats.py`) [S, from the code]. Exact percentiles come from the vehicle list, when an event includes it. If customers need exact 85th percentiles on busy roads, publish 1-mph histograms over 5–80 mph. That's about 76 bins, at most about 300 bytes per direction, which still fits in one 1,024-byte data operation [E].

## 7. Retention and exports

Proposed policy [A]: raw events 90 days in Postgres, then gzip JSON lines in S3 for the life of the account; per-window reports 3 years hot; hourly and daily rollups for the life of the account; per-vehicle records 13 months hot, then S3. Exports: CSV (today), a PDF study report, and an optional Parquet bulk export for consultants. Partition `reports` by month so that deleting old data is cheap, and snapshot nightly to S3 on top of the automated backups Lightsail and RDS include.

## 8. Reliability

- **Duplicates:** keep the `(device_id, published_ms)` unique key and insert with `ON CONFLICT DO NOTHING`.
- **Gaps:** the firmware already merges a failed publish into the next window and widens `w`. The cloud marks a device "late" after 45 minutes without a report and emails the organization's admins after 3 hours.
- **Queue:** SQS keeps messages for up to 14 days [A]. Anything that fails three times goes to a dead-letter queue. Alarm when the oldest message is more than 30 minutes old.
- **Clock:** when `t = 0`, keep estimating the start from `published_at`, as the API does now.
- **Uptime:** an external monitor on `/api/v1/health`.

## 9. Firmware OTA

Set `PRODUCT_VERSION`, upload the product firmware, release it to the `beta` device group, then to everyone ([products](https://docs.particle.io/getting-started/products/introduction-to-products/)) [S]. OTA doesn't use data operations ([pricing FAQ](https://www.particle.io/pricing/)) [S], but it does use battery and airtime: hold updates while the battery is below 40 % [A, choice], and keep the existing `firmwareUpdateMaxTime` handling. Device OS upgrades go out with product firmware, after testing on bench units.

## 10. Security

- **On the device:** only Particle's device keys. No AWS keys, API keys or Wi-Fi credentials.
- **Particle → AWS:** an IAM user limited to `sqs:SendMessage` on one queue. Its keys are stored in the Particle integration and rotated every year.
- **Webhooks:** Particle supports basic auth and custom headers, and documents no request signing (HMAC) ([webhooks](https://docs.particle.io/reference/cloud-apis/webhooks/)) [S]. Use HTTPS and a random 32-byte secret in an `Authorization` header, and compare it in constant time. With SQS, there's no public ingest endpoint at all.
- **Particle API token** (claim, SIM, Ledger): a product API user with only the scopes it needs, kept in Secrets Manager. Every SIM and claim action goes in an audit log.
- **Customer data:** TLS everywhere, encrypted storage (Lightsail's 2 GB+ database plans [S]; RDS also supports it [A, not re-checked]), RLS, and API keys stored hashed.

## 11. Particle features that replace parts of the plan

- **Ledger** (Cloud-to-Device): pushes site settings to the device instead of Particle functions, which cost a data operation per call. Needs Device OS 6.1.0+ [S].
- **Integrations (SQS):** durable ingest [S].
- **Logic:** could validate or reshape events, or compute alerts. It can't make outbound HTTP calls [S].
- **Device groups and product firmware:** staged OTA [S].
- **Fleet health ("Insights"):** listed as "coming soon" on the pricing page [S], so build your own "late device" checks for now.

## 12. Domain, DNS, TLS and email

| Host | Serves | TLS certificate |
|---|---|---|
| `street-ops.com` | Marketing site and the QR landing page `/s/<claim-id>` | ACM (AWS Certificate Manager, free) on CloudFront |
| `app.street-ops.com` | Customer dashboard | ACM on CloudFront, or Let's Encrypt through Caddy on the Lightsail instance |
| `api.street-ops.com` | Customer API `/v1/…` and `/ingest/particle` | Let's Encrypt through Caddy on Lightsail. ACM once it sits behind a load balancer |

- **DNS:** use **Route 53** to keep one bill and get automatic ACM validation (about $0.50 per hosted zone a month [A]). **Cloudflare** (free plan) is the alternative if you want its proxy and DDoS protection in front of the marketing site. Pick one and keep all records there.
- **Email:** `support@street-ops.com` as a shared mailbox (Google Workspace or Microsoft 365) or as forwarding. Send sign-up and alert emails through **Amazon SES**, which Cognito can use. Publish SPF, DKIM (SES Easy DKIM) and a DMARC record before the first customer email, or municipal mail filters will reject it [A].
- The QR URL is printed on hardware, so `street-ops.com/s/…` must keep working for the product's life, whatever happens to the app.
