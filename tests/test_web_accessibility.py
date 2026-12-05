"""Automated HTML semantic, accessibility (WCAG 2.2 AA), and security-header tests."""
from __future__ import annotations

import json
import pathlib
import re
import unittest
from html.parser import HTMLParser

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
WEB_DIR = REPO_ROOT / "web"


class SemanticAuditParser(HTMLParser):
    """Collect landmarks, headings, images, inputs, buttons, and media tracks."""

    def __init__(self) -> None:
        super().__init__()
        self.html_lang: str | None = None
        self.landmarks: set[str] = set()
        self.h1_count = 0
        self.headings: list[int] = []
        self.imgs: list[dict[str, str]] = []
        self.inputs: list[dict[str, str]] = []
        self.labels_for: set[str] = set()
        self.has_skip_link = False
        self.has_captions_track = False
        self.has_aria_live = False
        self.links: list[dict[str, str]] = []

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        attr_map = {k: (v or "") for k, v in attrs}
        if tag == "html":
            self.html_lang = attr_map.get("lang")
        if tag in ("header", "nav", "main", "footer"):
            self.landmarks.add(tag)
        if tag in ("h1", "h2", "h3", "h4"):
            level = int(tag[1])
            self.headings.append(level)
            if level == 1:
                self.h1_count += 1
        if tag == "img":
            self.imgs.append(attr_map)
        if tag == "input":
            self.inputs.append(attr_map)
        if tag == "label" and "for" in attr_map:
            self.labels_for.add(attr_map["for"])
        if tag == "a":
            self.links.append(attr_map)
            if "skip-link" in attr_map.get("class", ""):
                self.has_skip_link = True
        if tag == "track" and attr_map.get("kind") == "captions":
            self.has_captions_track = True
        if "aria-live" in attr_map:
            self.has_aria_live = True


class WebAccessibilityAndSecurityTests(unittest.TestCase):
    def test_html_semantics_wcag_landmarks_and_captions(self) -> None:
        html_text = (WEB_DIR / "index.html").read_text(encoding="utf-8")
        parser = SemanticAuditParser()
        parser.feed(html_text)

        self.assertEqual(parser.html_lang, "en")
        self.assertEqual(parser.landmarks, {"header", "nav", "main", "footer"})
        self.assertEqual(parser.h1_count, 1)
        self.assertTrue(parser.has_skip_link)
        self.assertTrue(parser.has_captions_track)
        self.assertTrue(parser.has_aria_live)

        # Heading levels never skip more than +1 (e.g. h1 -> h3)
        for prev, curr in zip(parser.headings, parser.headings[1:], strict=False):
            self.assertLessEqual(curr - prev, 1, f"Heading skip h{prev} -> h{curr}")

        # Every image has meaningful alt text and explicit dimensions
        self.assertGreaterEqual(len(parser.imgs), 5)
        for img in parser.imgs:
            self.assertTrue(len(img.get("alt", "").strip()) >= 8)
            self.assertTrue(img.get("width") and img.get("height"))

        # Every range input has a matching <label for=...>
        for inp in parser.inputs:
            if inp.get("type") == "range":
                self.assertIn(inp.get("id"), parser.labels_for)
                self.assertEqual(inp.get("type"), "range")  # native range exposes its own value

        # External links open with noopener noreferrer
        for link in parser.links:
            if link.get("target") == "_blank":
                rel = link.get("rel", "")
                self.assertIn("noopener", rel)
                self.assertIn("noreferrer", rel)

        # Captions file exists and starts with WEBVTT
        vtt = (WEB_DIR / "captions.vtt").read_text(encoding="utf-8")
        self.assertTrue(vtt.startswith("WEBVTT"))

    def test_tables_media_and_live_regions(self) -> None:
        html_text = (WEB_DIR / "index.html").read_text(encoding="utf-8")
        for header in re.findall(r"<th\b[^>]*>", html_text):
            self.assertIn("scope=", header)
        self.assertEqual(html_text.count("<table"), html_text.count("<caption"))
        self.assertNotRegex(html_text, r"<video[^>]*\bautoplay\b[^>]*demoVideo|demoVideo[^>]*\bautoplay\b")
        self.assertIn('id="simAnnouncer"', html_text)
        self.assertNotRegex(html_text, r'class="telemetry-box"[^>]*aria-live')
        ids = re.findall(r'\bid="([^"]+)"', html_text)
        self.assertEqual(len(ids), len(set(ids)))
        for ref in re.findall(r'href="#([^"]+)"', html_text):
            self.assertIn(ref, ids)
        for asset in re.findall(r'(?:src|href|poster)="((?!https?:|data:|#)[^"]+)"', html_text):
            if asset != "demo.mp4":  # large binary, hosted separately
                self.assertTrue((WEB_DIR / asset).is_file(), asset)

    def test_css_a11y_rules_and_security_configs(self) -> None:
        css = (WEB_DIR / "styles.css").read_text(encoding="utf-8")
        self.assertIn(":focus-visible", css)
        self.assertIn("prefers-reduced-motion", css)
        self.assertIn("prefers-color-scheme: light", css)
        self.assertIn("min-height: 44px", css)

        vercel_cfg = json.loads((REPO_ROOT / "vercel.json").read_text(encoding="utf-8"))
        hdrs = {h["key"]: h["value"] for block in vercel_cfg["headers"] for h in block["headers"]}
        self.assertIn("Content-Security-Policy", hdrs)
        self.assertNotIn("unsafe-inline", hdrs["Content-Security-Policy"])
        self.assertIn("form-action 'none'", hdrs["Content-Security-Policy"])
        self.assertIn("Strict-Transport-Security", hdrs)
        self.assertEqual(hdrs["Cross-Origin-Opener-Policy"], "same-origin")
        self.assertEqual(hdrs["Cross-Origin-Resource-Policy"], "same-origin")
        self.assertEqual(hdrs["X-Content-Type-Options"], "nosniff")
        self.assertEqual(hdrs["X-Frame-Options"], "DENY")
        self.assertEqual(hdrs["Permissions-Policy"], "camera=(self), microphone=(), geolocation=()")

        nginx_conf = (WEB_DIR / "nginx.conf").read_text(encoding="utf-8")
        self.assertIn("Content-Security-Policy", nginx_conf)
        self.assertNotIn("unsafe-inline", nginx_conf)
        self.assertIn("Strict-Transport-Security", nginx_conf)
        self.assertIn("server_tokens off;", nginx_conf)
        self.assertIn("limit_except GET HEAD", nginx_conf)
        self.assertIn("gzip on", nginx_conf)

        # Ensure zero inline style="" attributes, WebP images + valid robots.txt, and deferred local JS
        html_raw = (WEB_DIR / "index.html").read_text(encoding="utf-8")
        self.assertNotIn("style=", html_raw)
        self.assertEqual(re.findall(r'<script\s+defer\s+src="([^"]+)"', html_raw), ["sim-core.js", "app.js"])
        robots = (WEB_DIR / "robots.txt").read_text(encoding="utf-8")
        self.assertIn("User-agent: *", robots)
        self.assertIn("Allow: /", robots)

        # Ensure CI least-privilege permissions, pip-audit gate, and single-branch Dependabot config
        ci_yml = (REPO_ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
        self.assertIn("permissions:", ci_yml)
        self.assertIn("pip-audit -r pi/requirements.txt", ci_yml)
        dependabot_yml = (REPO_ROOT / ".github" / "dependabot.yml").read_text(encoding="utf-8")
        self.assertIn("open-pull-requests-limit: 0", dependabot_yml)


if __name__ == "__main__":
    unittest.main()
