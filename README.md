# Support Fins for Fusion

**DISCLAIMER: This is pure AI slop!**

A Fusion add-in that adds snap-off support fins to flat parts that you print **tilted on one edge**, for example a plate printed at 45°.

You pick the face that will point down toward the print bed and the edge that will rest on the bed. The add-in fills the space between that face and the bed with a row of thin triangular fins. Each fin:

- stands on the bed with a wide, flat foot, so it doesn't tip over,
- holds the part through small tabs, so it snaps off cleanly after printing,
- slopes at the print angle, so the fins themselves print without supports.

The part's orientation in Fusion doesn't matter. The print orientation is worked out from the face and edge you pick, and you turn the part to match in your slicer.

> **Status:** early development (0.x). Expect rough edges, and please report problems.

## Installation

1. Download or clone this repository.
2. In Fusion, open **Utilities → Add-Ins** (or press **Shift+S**).
3. Click **+** and choose **Script or add-in from device**. In older versions, open the **Add-Ins** tab and click the green **+** next to **My Add-Ins**.
4. Select the `SupportFins` folder, the one that contains `SupportFins.py`.
5. Select **SupportFins** in the list and click **Run**. Tick **Run on Startup** to load it every time Fusion starts.

The **Support Fins** command now appears under **Solid → Create**.

To update to a newer version, replace the files, then click **Stop** and **Run** in the Add-Ins window, or restart Fusion. The version number appears at the top of the command dialog.

## Usage

1. Run **Solid → Create → Support Fins**.
2. **Bottom face:** click the flat face that will face down toward the print bed.
3. **Bed edge:** click the straight edge of that face that will rest on the bed.
4. Adjust the settings. The preview updates as you go.
5. Click **OK**.

In your slicer, place the part on the edge you picked and tilt it to the print angle, so that the fins' feet lie flat on the bed. If you kept the fins as separate bodies, export them together with the part so the slicer places them together.

If the fins appear on the wrong side of the part, select the opposite face instead. Fins are always added on the side of the face you pick.

## Settings

| Setting | Default | Description |
|---|---|---|
| Print angle | 45° | Angle between the face and the print bed. |
| Fin shape | Straight down to the bed | **Straight down:** the fin's outer edge drops vertically from the part to the bed. **Square to the part:** the outer edge stands at 90° to the face, so the fin reaches further out. |
| Number of fins | 3 | How many fins to place along the bed edge. |
| Placement | Evenly spread | **Evenly spread:** equal spacing, with half a space at each end. **Outer fins near the ends:** the first and last fins sit *End inset* from the ends of the edge, and the rest are spread evenly between. |
| End inset | 3 mm | Distance from each end of the edge to the outermost fins. Only used with *Outer fins near the ends*. |
| Fin reach | 100 % | How far up the face the fins go, as a share of the face's width measured from the bed edge. |
| Fin thickness | 1.2 mm | Thickness of each fin. |
| Foot width | 12 mm | Width of the flat foot under each fin. The foot's corners are rounded with a radius of (foot width − fin thickness) / 2, so the rounding runs right up to the fin's sides and keeps the corners from lifting. Feet never extend past the ends of the edge. Set it to the fin thickness or less for no feet. |
| Foot height | 0.6 mm | Thickness of the foot. |
| Lattice | Off | Cuts diamond-shaped holes through each fin to save material and print time, with strut-width material between them and a solid border around the fin. The dialog shows the hole size in use. Only whole diamonds are cut. Their steep sides print without support. |
| Automatic hole size | On | Sizes the holes so that five diamonds, twice as tall as they are wide, fit across the bottom of the fin. Untick it to set *Hole width* and *Hole height* yourself; they start from the automatic size. Only used with *Lattice*. |
| Hole width | 5 mm | Width of each diamond hole, tip to tip. Only used when *Automatic hole size* is off. Small holes on a big fin take a long time to build, so more than 150 holes per fin is refused with a message. |
| Hole height | 10 mm | Height of each diamond hole, tip to tip. Taller than the width gives steeper sides, which print more cleanly. Only used when *Automatic hole size* is off. |
| Strut width | 1.5 mm | Width of the material between holes, and of the solid border around the fin. Only used with *Lattice*. |
| Tabs per fin | 2 | Tabs connecting each fin to the part. There is always one at the top and one at the bottom; extra tabs go between. |
| Tab length | 2 mm | How far each tab reaches from the fin to the part. This sets how far the fin stands off the part. 0 puts the fin directly against the part, without tabs. |
| Tab width | 2 mm | Width of each tab along the face. Narrower tabs snap off more easily. |
| Snap-off gap | 0 mm | Gap between the end of each tab and the part. 0 means the tabs touch the part. |
| Result | New bodies | **New bodies:** fins are separate bodies. **Join to part:** fins are merged into the part. |

## Notes and limitations

- The face must be flat and the edge must be straight.
- In a parametric design, the fins are added in a base feature named *Support Fins*. In a direct design, they are added as plain bodies.
- The fins are trimmed to keep clear of the rest of the part, such as lips, ribs and holes. The clearance around those features is an approximation.
- On faces that aren't rectangular, a fin may hang partly past the face's outline.
- If the fins or feet are wider than the spacing between them, you'll get a warning, because neighbouring fins will merge.

## Requirements

- Autodesk Fusion on Windows or macOS.
