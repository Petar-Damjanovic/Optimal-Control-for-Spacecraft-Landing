"""Build the leaderboard zip for Question 5: submission.py, its helper modules and the complete lander/ package.

Run from the starter_kit folder:
    python scripts/make_submission_zip.py
Writes dist/submission.zip. The server provides its own lander package, but that is the starter-kit template: the
Question 3-4 code (lander/lcvx.py, lander/controllers.py) raises NotImplementedError there. The zip therefore ships
the completed lander/ folder next to submission.py, which the submission imports first (the format of
good_format_submission.zip, which the leaderboard accepts). Add new helper modules to FILES as the solution grows.
"""
import os
import sys
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
FILES = ["submission.py", "hazard_cascade.py", "hazard_geometry.py", "cascade_tuned.py",   # in submissions/
         "gcs_planner.py", "wdro.py", "wdro_errors.npz",     # GCS corridors, Wasserstein-DRO margins and their data
         "gust_kf.py", "safety_filter.py",                     # Kalman filter of the gust, barrier safety filter
         "good_controller.py",                                 # the good-format controller used by switch="good"
         "landing_mpc.py"]                                     # v5: stochastic tube MPC of the final descent


def main():
    # --public: dist/submission_public.zip, whose submission.py is submissions/submission_public.py (the settings
    # chosen per scenario on the public seeds); the robust dist/submission.zip is left as it is
    public = "--public" in sys.argv
    os.makedirs(os.path.join(ROOT, "dist"), exist_ok=True)
    path = os.path.join(ROOT, "dist", "submission_public.zip" if public else "submission.zip")
    lander = sorted(f for f in os.listdir(os.path.join(ROOT, "lander")) if f.endswith(".py"))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for name in FILES:
            src = "submission_public.py" if (public and name == "submission.py") else name
            z.write(os.path.join(ROOT, "submissions", src), arcname=name)
        for name in lander:                                   # the completed package, Questions 3-4 included
            z.write(os.path.join(ROOT, "lander", name), arcname=f"lander/{name}")
    with zipfile.ZipFile(path) as z:
        print(f"{path}: {', '.join(z.namelist())}")


if __name__ == "__main__":
    main()
