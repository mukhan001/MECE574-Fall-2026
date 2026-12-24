from robodk import robolink

RDK = robolink.Robolink()
name = "Plate_200x240x10"
plate = RDK.Item(name, robolink.ITEM_TYPE_OBJECT)

if not plate.Valid() or plate.Name() != name:
    raise RuntimeError("Could not find the copied plate: " + name)

plate.Scale([1.0, 1.2, 1.0])
RDK.ShowMessage("Copied plate resized to 200 x 240 x 10 mm.", True)