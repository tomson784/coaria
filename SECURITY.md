# Security policy

English | [日本語](SECURITY.ja.md)

## Contents

<!-- toc:start -->
- [Supported versions](#supported-versions)
- [Reporting a vulnerability](#reporting-a-vulnerability)
- [Scope](#scope)
<!-- toc:end -->

## Supported versions

COARIA is a research prototype before 1.0. Only the `main` branch receives fixes.

## Reporting a vulnerability

Please report vulnerabilities privately through GitHub private vulnerability reporting
(the repository's **Security** tab, **Report a vulnerability**). Do not open a public issue,
pull request or discussion for a suspected vulnerability.

Include what you can: the affected commit, the component, steps to reproduce, and the impact you
expect. Do not attach confidential CAD data, rosbags, site data or credentials.

This is a research project: responses are best effort, and there is no guaranteed response time.

## Scope

In scope: the code and configuration in this repository, for example the ROS 2 bridge and its
shared-memory transport, configuration and profile parsing, scripts, and the Docker files.

Out of scope:

- Vulnerabilities in third-party dependencies (Genesis, PyTorch, ROS 2, ...) that are not caused by
  how COARIA uses them; please report those upstream.
- The Docker images built from this repository: they are for local use and are not distributed.
