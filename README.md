# KARMA — RoboCup SML 2026 Documentation

Technical documentation portal for **KARMA**, Team RoboManipal's autonomous mobile manipulation platform engineered for the **RoboCup Smart Manufacturing League (SML) 2026**, hosted at [docs.robomanipal.com](https://docs.robomanipal.com).

---

## Documentation Structure

All editable documentation sources live under [`source/`](source/):

- **[`source/mobile_base/`](source/mobile_base/)**: 4-wheel Mecanum drivetrain, spring-loaded dead-wheel odometry pods, optical flow sensor, 24 V power distribution PCB, FreeRTOS motor control, sensor fusion, and Nav2/SLAM navigation stack.
- **[`source/manipulator/`](source/manipulator/)**: 5-DOF articulated arm, 20:1 cycloidal gearboxes, carbon-fiber composite links, solenoid joint braking, distributed joint controller PCBs, conformal gripper, MoveIt 2 motion planning, and AgileX Piper workbench arm.
- **[`source/perception/`](source/perception/)**: RGB-D vision pipeline fusing YOLOv8 oriented bounding box tracking with PCL RANSAC filtering and multi-frame 6-DOF grasp/place pose estimation.
- **[`source/autonomy/`](source/autonomy/)**: Referee box integration, Unified Planning (`pyperplan` / `fast-downward`) task synthesis for produce and recycle orders, and mission execution.

---

## Contributor Guide: Local Setup & Pull Requests

### Prerequisites
- [Git](https://git-scm.com/downloads)
- [Python 3.10+](https://www.python.org/downloads/) (with `pip`)

### 1. Clone the Repository & Create a Branch
Always work on a new branch rather than committing directly to `main`:

```bash
git clone https://github.com/Team-RoboManipal-RoboCup/docs.git
cd docs
git checkout -b docs/your-topic-name
```
*(If you do not have direct write access to the repository, **Fork** it on GitHub first, clone your fork, and open a Pull Request from your fork back to `Team-RoboManipal-RoboCup/docs` `main`.)*

### 2. Set Up a Virtual Environment & Install Dependencies
Using a virtual environment keeps project packages isolated (`.venv/` is already ignored by Git).

**Windows (PowerShell):**
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r source/requirements.txt
```
*(If PowerShell blocks script activation, run `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once, or run `.\.venv\Scripts\python.exe -m pip install -r source/requirements.txt` directly.)*

**macOS / Linux:**
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r source/requirements.txt
```

### 3. Edit Documentation & Add Assets
- Edit the relevant `.md` file inside `source/<subsystem>/`.
- Place any new images/diagrams in that subsystem's `assets/` folder (e.g., `source/manipulator/assets/my_diagram.png`) using lowercase `snake_case` filenames, and reference them with relative paths (`assets/my_diagram.png`).
- If you add a **new `.md` page**, add its filename (without `.md`) to the hidden `{toctree}` block in that subsystem's `index.md` and add a matching card if appropriate.
- **Do not commit `build/`** — `build/` is generated locally and ignored by Git; Vercel rebuilds the live site automatically on deploy.

### 4. Build & Preview Locally
Rebuild the static HTML and inspect your changes in the browser before pushing:

```bash
python -m sphinx -b html source build/html
python -m http.server 8000 --directory build/html
```
Open [http://localhost:8000](http://localhost:8000) to verify formatting, images, math equations, Mermaid diagrams, and both Light/Dark modes. Press `Ctrl + C` in the terminal to stop the preview server.

*(Make sure `python -m sphinx -b html source build/html` finishes with zero errors/warnings before opening a PR.)*

### 5. Commit, Push & Open a Pull Request
```bash
git status
git add source/
git commit -m "Describe your documentation update"
git push -u origin docs/your-topic-name
```
1. Open [github.com/Team-RoboManipal-RoboCup/docs](https://github.com/Team-RoboManipal-RoboCup/docs) in your browser.
2. Click the **"Compare & pull request"** banner that appears for your branch (base: `main` ← compare: `docs/your-topic-name`).
3. Add a brief summary of what you updated and click **Create pull request**.

---

## Deployment

- **Vercel** ([vercel.json](vercel.json)): Builds inside an isolated `.venv` using `LC_ALL=C.UTF-8 LANG=C.UTF-8 PYTHONUTF8=1`, serves `build/html/` statically at [docs.robomanipal.com](https://docs.robomanipal.com), and includes Vercel Web Analytics ([source/_templates/layout.html](source/_templates/layout.html)).
- **Read the Docs** ([.readthedocs.yaml](.readthedocs.yaml)): Configured for Ubuntu 24.04 / Python 3.13 Sphinx builds.

---

## Tech Stack

- **Engine**: [Sphinx](https://www.sphinx-doc.org/)
- **Markup**: [MyST-Parser](https://myst-parser.readthedocs.io/) (Markdown + MathJax)
- **Theme**: [PyData Sphinx Theme](https://pydata-sphinx-theme.readthedocs.io/) (`pydata-sphinx-theme`)
- **UI & Diagrams**: [sphinx-design](https://sphinx-design.readthedocs.io/), [sphinxcontrib-mermaid](https://github.com/mgaitan/sphinxcontrib-mermaid), [sphinx-copybutton](https://sphinx-copybutton.readthedocs.io/)
