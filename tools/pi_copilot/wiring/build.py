"""Puts the wire list, the drawing and the library into one page that opens anywhere."""
import re
r = lambda f: open(f, encoding="utf-8").read()
wires = re.sub(r"^export ", "", r("wires.js"), flags=re.M)
code = ("const {WIRES,NANO_L,NANO_R,JOY,RESISTOR}=(()=>{" + wires
        + "\nreturn {WIRES,NANO_L,NANO_R,JOY,RESISTOR}})();\n{\n" + r("main.js") + "\n}")
assert "</script" not in code + r("lib.js")
page = r("page.html").replace("<script>/*CODE*/</script>", "<script>" + r("lib.js") + "</script><script>" + code + "</script>")
open("cockpit_panel_wiring.html", "w", encoding="utf-8", newline="\n").write(page)
print(len(page) // 1024, "KB")
