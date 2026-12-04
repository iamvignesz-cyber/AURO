# Deployment Guide (Google Cloud Run & Vercel)

## Option A: Google Cloud Run (`web/Dockerfile`)

Deploy the static showcase + simulator + `demo.mp4` on Google Cloud Run (`$PORT=8080`, non-root `nginxinc/nginx-unprivileged`, gzip + CSP/security headers):

```bash
gcloud config set project YOUR_GCP_PROJECT_ID
gcloud run deploy meta-monkey-demo \
  --source . \
  --platform managed \
  --region asia-south1 \
  --allow-unauthenticated \
  --port 8080
```

Or deploy directly from the `web/` build context using `web/Dockerfile`:

```bash
gcloud run deploy meta-monkey-demo \
  --source web \
  --platform managed \
  --region asia-south1 \
  --allow-unauthenticated \
  --port 8080
```

GitHub Actions manual deployment workflow is also included at `.github/workflows/deploy-cloudrun.yml` (set `GCP_PROJECT_ID` and `GCP_SA_KEY` repository secrets).

## Option B: Vercel Mirror (`vercel.json`)

The production mirror is live at `https://meta-monkey-4wd-robot.vercel.app` using `outputDirectory: "web"` and security headers in `vercel.json`.
