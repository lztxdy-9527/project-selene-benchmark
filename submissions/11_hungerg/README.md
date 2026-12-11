# SELENE Rescue v19

Entry point: `entry.py`. Six RT-10 Hammer solid boosters assist the Mainsail during ascent. The Mainsail is attached directly to four independent FL-T800 tanks, while a lower separator releases the SRB carrier after ascent. The retained Mainsail performs circularization, rendezvous, native docking, crew transfer and deorbit. A second separator releases the Mk1-3 return capsule immediately before reentry. The program logs the target port, native docking state and each crew compartment, and calls native recovery when KSP confirms the vessel recoverable.

Craft: `SELENE-RESCUE-v13.craft`, a clean native VAB save using approved stock parts: Mainsail, six Hammer solid boosters, one X200-32 SRB carrier, two stack separators, four FL-T800 upper tanks, an Mk1-3 capsule, docking port, OKTO2, four Mk16-XL parachutes and a PB-NUK RTG. Native dependency: kRPC 0.5.4 SpaceCenter service on the sandbox loopback port; the client library is vendored under `vendor/`.
