# Operational mode integration roadmap

![Proposed coordination between operational modes and navigation configurations](../img/architecture/system-overview.png)

**Status: planned.** The current reference experiment records the selected social navigation profile, perception events, interaction decisions and navigation outcome during an encounter.

1. Identify the decisions already made by each navigation configuration
   and the specific decision an operational mode should inform.
2. Define its inputs, output message, validity period and consuming node.
   Specify how the coordinator handles late or unavailable output.
3. Replay recorded encounters and compare the resulting decisions with
   the reference run before enabling the integration in a physical trial.

Document the implementing package, launch argument and supported
deployments after those interfaces have been exercised. See
[social navigation](social-navigation.md) for the current encounter
workflow and [deployment](deployment.md) for software placement.