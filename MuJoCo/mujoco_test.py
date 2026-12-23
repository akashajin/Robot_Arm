from pathlib import Path
import mujoco

xml_path = Path(__file__).resolve().parent / "arm.xml"

print("XML path:", xml_path)
print("Exists:", xml_path.is_file())
print("Size:", xml_path.stat().st_size if xml_path.is_file() else "Missing")

model = mujoco.MjModel.from_xml_path(str(xml_path))
print("Model loaded successfully!")

import mujoco.viewer

data = mujoco.MjData(model)

mujoco.viewer.launch(model, data)