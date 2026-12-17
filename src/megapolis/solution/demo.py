"""Plan a trip past two stops to a parking sign."""
from megapolis.field_scenario import compile_plan


def main():
    signs = [
        dict(house=6, side=0, slot=1, direction=1, type="bus"),
        dict(house=6, side=1, slot=1, direction=2, type="straight"),
        dict(house=16, side=1, slot=1, direction=2, type="bus"),
        dict(house=16, side=2, slot=1, direction=3, type="park"),
    ]
    plan = compile_plan({"signs": signs})
    if not plan["valid"]:
        raise SystemExit(plan["errors"])
    for step in plan["steps"]:
        row, col = divmod(step["cell"], 5)
        print(f"{'ABCDE'[col]}{row + 1}", "→↓←↑"[step["heading"]], *step["labels"])


if __name__ == "__main__":
    main()
