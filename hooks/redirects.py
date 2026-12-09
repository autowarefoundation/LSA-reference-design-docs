"""Write a redirect page at each old address of a moved page.

The guideline moved its pages to the six sections of the reference design
template. This hook keeps the old addresses working without a plugin, because
the deploy-docs action installs a fixed list of MkDocs packages.
"""

import html
import os
import posixpath

AUTOWARE_DOCS = "https://autowarefoundation.github.io/autoware-documentation/main/reference-design/"

# Old directory URL -> new directory URL in this site, or an absolute URL.
REDIRECTS = {
    "get-started/find-your-reference-design/": "",
    "get-started/build-examples/": "platform/options/",
    "get-started/RoboRacer/": AUTOWARE_DOCS + "get-started/RoboRacer/",
    "get-started/GoKart/": AUTOWARE_DOCS + "get-started/GoKart/",
    "get-started/AutoSDV/": AUTOWARE_DOCS + "get-started/AutoSDV/",
    "get-started/Delivery/": AUTOWARE_DOCS + "get-started/Delivery/",
    "system-configuration/": "platform/",
    "odd-definition/": "operating-domain/",
    "odd-definition/outdoor/": "operating-domain/scenarios/",
    "odd-definition/indoor/": "operating-domain/",
    "odd-definition/HARA/": "operating-domain/risk-assessment/",
    "odd-definition/HARA/ASIL/": "operating-domain/risk-assessment/ASIL/",
    "odd-definition/HARA/SOTIF/": "operating-domain/risk-assessment/SOTIF/",
    "hardware-configuration/": "platform/",
    "hardware-configuration/chassis/": "platform/vehicle/",
    "hardware-configuration/ECUs/": "platform/compute/",
    "hardware-configuration/ECUs/ARM/": "platform/compute/arm/",
    "hardware-configuration/ECUs/x86_64/": "platform/compute/x86-64/",
    "hardware-configuration/Sensors-and-Actuators/": "platform/sensors/",
    "hardware-configuration/Sensors-and-Actuators/lidars/": "platform/sensors/",
    "software-configuration/": "integration/",
    "software-configuration/getting-started/": "integration/getting-started/",
    "software-configuration/x86_64-based_ECU/": "integration/x86-64-ecu/",
    "software-configuration/x86_64-based_ECU/source-installation/": "integration/x86-64-ecu/source-installation/",
    "software-configuration/ARM-based_ECU/": "integration/arm-ecu/",
    "software-configuration/sensor-configuration/": "integration/sensors/",
    "software-configuration/middleware-configuration/": "software/middleware/",
    "software-configuration/workflow-customization/": "integration/workflow-customization/",
    "software-configuration/package-creation/": "integration/package-creation/",
    "evaluation-and-testing/": "evaluation/",
}

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Redirecting...</title>
<link rel="canonical" href="{url}">
<meta http-equiv="refresh" content="0; url={url}">
<script>window.location.replace("{url}" + window.location.hash);</script>
</head>
<body>This page moved to <a href="{url}">{url}</a>.</body>
</html>
"""


def target_url(old, new):
    """Return the address of the new page, relative to the old page."""
    if new.startswith("https://"):
        return new
    relative = posixpath.relpath(new or ".", old.rstrip("/"))
    return relative.rstrip("/") + "/" if relative != "." else "./"


def on_post_build(config, **kwargs):
    site_dir = config["site_dir"]
    for old, new in REDIRECTS.items():
        path = os.path.join(site_dir, old, "index.html")
        if os.path.exists(path):
            continue  # A real page has this address now.
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as file:
            file.write(PAGE.format(url=html.escape(target_url(old, new), quote=True)))
