"""NetraVis6L_USB IR dot projector on / off.

Run in Window > Script Editor (File > Open > Run) with a NetraVis6L_USB in the stage.

ON = True   both emitters on (inputs:intensity = info:projector:on_intensity), and every other light
            in the stage held at intensity 0. Isaac Sim has no infrared, so scene light reaches the IR
            cameras and washes the dots out, and pseudo depth then finds nothing to match. The hold is
            an override on the session layer: your lights keep their own values and a save keeps
            them.
ON = False  both emitters off, and the override removed: every light is back as you had it.

Keep the projector on for the IR pair and pseudo depth, off for RGB: the dots land in the RGB image
too, and while it is on the scene is lit by the projector alone.
"""
import omni.usd
from pxr import Sdf, Usd, UsdLux

ON = True

stage = omni.usd.get_context().get_stage()
emitter_roots = [p for p in stage.Traverse()
                 if p.GetName() == "IREmitter" and p.GetAttribute("info:projector:on_intensity").IsValid()]
assert emitter_roots, "no NetraVis6L_USB in the stage: add one from the Create menu first"


def is_light(p):
    return p.HasAPI(UsdLux.LightAPI) or p.IsA(UsdLux.BoundableLightBase) or p.IsA(UsdLux.NonboundableLightBase)


def is_projector(p):
    a = p.GetAttribute("isProjector")
    return bool(a and a.IsValid() and a.Get())


# the projector emitters
for root in emitter_roots:
    level = float(root.GetAttribute("info:projector:on_intensity").Get()) if ON else 0.0
    for e in root.GetChildren():
        if is_light(e):
            e.GetAttribute("inputs:intensity").Set(level)

# every other light: held at 0 on the session layer while on, override removed when off
session = stage.GetSessionLayer()
changed = []
with Usd.EditContext(stage, session):
    for p in stage.Traverse():
        if not is_light(p) or is_projector(p):
            continue
        own = session.GetPrimAtPath(p.GetPath())
        if own and own.specifier == Sdf.SpecifierDef:
            continue                           # a viewport light rig, not a stage light
        a = p.GetAttribute("inputs:intensity")
        if not (a and a.IsValid()):
            continue
        if ON:
            if a.Get() != 0.0:
                a.Set(0.0)
                changed.append(str(p.GetPath()))
        else:
            spec = session.GetAttributeAtPath(a.GetPath())
            if spec and spec.HasDefaultValue():
                a.Clear()                      # back to the value in your own layer
                changed.append(str(p.GetPath()))

print(f"[projector] {'on' if ON else 'off'}: {len(emitter_roots) * 2} emitters; "
      f"other lights {'held at 0' if ON else 'restored'}: {changed or 'none'}")
