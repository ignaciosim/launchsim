*launchsim · [Contents](../README.md#contents) · [← 10. Known limits and next steps](10-known-limits-and-next-steps.md) · [12. Coming home: a guided entry capsule (step 9) →](12-coming-home-a-guided-entry-capsule.md)*

## 11. Step 1: the J246 example

    PYTHONPATH=.pylib python3 fly_j246.py               # the stock script (ends at T+420 s)
    PYTHONPATH=.pylib python3 fly_j246.py --end 1200    # past its end: it falls back (impact about T+648 s)

Outputs: `results/j246/trajectory.csv` (SI units) and `overview.png`.

The J246 model is described by its authors as "rough, educational, ALPHA". It shows the JSBSim machinery we then
reused:
- ignition sequence and hold-down release;
- booster, escape-tower and core staging by dropping point masses;
- gimballed engines;
- guidance modes.

It does not reach orbit:
- its pitch program is horizontal by T+250 s at only 2.2 km/s;
- the core burns out at 5.0 km/s;
- the upper stage (0.6 MN on 220 t) can't make up the rest before it falls back.

That is a property of the example, not of JSBSim. The Electron-class work above reaches orbit with the same
simulator.

Main J246 results:
- lift-off T+12.5 s;
- max q 34 kPa at T+61 s (8.8 km, Mach 1.24);
- staging: boosters T+134 s, escape tower T+172 s, core T+398 s.

---

*[Contents](../README.md#contents) · [← 10. Known limits and next steps](10-known-limits-and-next-steps.md) · [12. Coming home: a guided entry capsule (step 9) →](12-coming-home-a-guided-entry-capsule.md)*
