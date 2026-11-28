---
layout: home

hero:
  name: OSRM
  text: API Documentation
  tagline: The Open Source Routing Machine - High performance routing engine for OpenStreetMap data
  actions:
    - theme: brand
      text: HTTP API
      link: /http
    - theme: alt
      text: View on GitHub
      link: https://github.com/Project-OSRM/osrm-backend
    - theme: alt
      text: Sponsor ❤
      link: https://github.com/sponsors/Project-OSRM

features:
  - icon: 🚗
    title: Route Service
    details: Find the fastest path between coordinates with support for turn-by-turn instructions.
  - icon: 📊
    title: Table Service
    details: Compute time and distance matrices between multiple locations for optimization problems.
  - icon: 🎯
    title: Trip Planning
    details: Solve the traveling salesman problem with the Trip service for optimal route ordering.
  - icon: 📍
    title: Nearest Service
    details: Snap coordinates to the street network and find the nearest road segments.
---

## Getting Started

OSRM provides powerful routing services through the HTTP API:

- **[HTTP API](./http.md)** - RESTful API for routing services

## Documentation

- [Developing](./developing.md) - Development guide
- [Profiles](./profiles.md) - Lua profile configuration
- [Testing](./testing.md) - Testing guidelines
- [Routed Service](./routed.md) - HTTP server configuration

## Resources

- [Project Website](https://project-osrm.org)
- [GitHub Repository](https://github.com/Project-OSRM/osrm-backend)
- [Issue Tracker](https://github.com/Project-OSRM/osrm-backend/issues)
