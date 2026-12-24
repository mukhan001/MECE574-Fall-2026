from robodk.robolink import Robolink, ITEM_TYPE_PROGRAM, ITEM_TYPE_TARGET

RDK = Robolink()
programs = RDK.ItemList(ITEM_TYPE_PROGRAM, False)
targets = RDK.ItemList(ITEM_TYPE_TARGET, False)
failed = []
counts = [0, 0]
for group, items in enumerate((programs, targets)):
    for item in items:
        try:
            item.setVisible(False)
            counts[group] += 1
        except Exception as exc:
            failed.append(str(exc))
RDK.Render(True)
message = 'Hidden paths: %d/%d; hidden targets: %d/%d. No movements or geometry changed.' % (counts[0], len(programs), counts[1], len(targets))
if failed:
    message += '\nVisibility errors: %d. See Python output.' % len(failed)
    print('\n'.join(failed))
RDK.ShowMessage(message)
