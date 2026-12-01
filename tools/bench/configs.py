"""
Benchmark configurations: name -> environment variables for the SICNav server
(and JMID worker). See run_sicnav.sh / run_CBF_crossing.sh for the meaning.
"""

BASE = {  # run_sicnav.sh defaults (tuned 2026-11-10)
    "SICNAV_HUMAN_RADIUS": "0.4",
    "SICNAV_PRED_TOL": "0.15",
    "SICNAV_ROBOT_MAX_SPEED": "0.5",
}


def cfg(**kw):
    d = dict(BASE)
    d.update({k: str(v) for k, v in kw.items()})
    return d


CONFIGS = {
    "circle": cfg(),
    "ellipse_cbf": cfg(SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    # longer MPC horizon (JMID forecasts 8 x 0.25 s)
    "circle_h6": cfg(SICNAV_HORIZ=6),
    "circle_h8": cfg(SICNAV_HORIZ=8),
    # MPC trusts humans less to step aside (ORCA reciprocity human-robot)
    "yield025": cfg(SICNAV_HUM_YIELD=0.25),
    "yield0": cfg(SICNAV_HUM_YIELD=0.0),
    # JMID per-human canonical frame (fixes heading-dependent under-prediction)
    "canon": cfg(SICNAV_JMID_CANON=1),
    "canon_h6": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=6),
    "canon_ecbf": cfg(SICNAV_JMID_CANON=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    "canon_h7": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=7),
    "canon_h6_it8": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=6, SICNAV_SQP_ITER=8, SICNAV_QP_ITER=8),
    "canon_dbg": cfg(SICNAV_JMID_CANON=1, SICNAV_DEBUG_LOG="bench_out/dbg_canon.jsonl"),
    # long-horizon sub-goal layer in the server
    "canon_sg": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1),
    "canon_h6_sg": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=6, SICNAV_SUBGOAL=1),
    "canon_ecbf_sg": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    "canon_h6_it8_sg": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=6, SICNAV_SQP_ITER=8, SICNAV_QP_ITER=8, SICNAV_SUBGOAL=1),
    # + safety shield / backup controller
    "canon_sg_sh": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1),
    "canon_h6_sg_sh": cfg(SICNAV_JMID_CANON=1, SICNAV_HORIZ=6, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1),
    "canon_ecbf_sg_sh": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    # final candidates: canonical JMID + sub-goal + shield + final approach
    "improved": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1),
    "improved_ecbf": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1,
                         SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    # tuning of the improved_ecbf layers (runtime knobs, no recompile)
    "imp_p16": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3, SICNAV_SUBGOAL_PASS=1.6),
    "imp_d16": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3, SICNAV_SUBGOAL_DSAFE=1.6),
    "imp_p16_d16": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3, SICNAV_SUBGOAL_PASS=1.6, SICNAV_SUBGOAL_DSAFE=1.6),
    "imp_sh08": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3, SICNAV_SHIELD_DCHECK=0.8),
    # subgoal side logic v2 (decided in the human's frame), with / without tuned knobs
    "imp2": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3),
    "imp2_tuned": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_HUMAN_SHAPE="ellipse", SICNAV_ELLIPSE_FRONT=1.0, SICNAV_CBF_GAMMA=0.3, SICNAV_SUBGOAL_PASS=1.6, SICNAV_SHIELD_DCHECK=0.8),
    "imp2_tuned_noecbf": cfg(SICNAV_JMID_CANON=1, SICNAV_SUBGOAL=1, SICNAV_SHIELD=1, SICNAV_ARRIVE=1, SICNAV_SUBGOAL_PASS=1.6, SICNAV_SHIELD_DCHECK=0.8),
    "circle_dbg": cfg(SICNAV_DEBUG_LOG="bench_out/dbg_circle.jsonl"),
}
