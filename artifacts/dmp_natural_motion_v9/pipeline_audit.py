from pathlib import Path
import csv, io, json, zipfile
import matplotlib; matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np
from aurora.simulation.dmp.cup_transfer import PHASES, _SceneKinematics, identify_phase_boundaries
from aurora.simulation.dmp.multidem import CHANNELS, align_to_reference, inspect_processed_archive, participant_split, retargeted_actuator_trajectory, select_medoid
from aurora.simulation.dmp.v9 import fit_v9, rollout_v9

ROOT=Path(r"C:\Users\cmr21001\Desktop\Clone"); OUT=ROOT/"artifacts/dmp_natural_motion_v9/pipeline_audit"; OUT.mkdir(parents=True,exist_ok=True)
RAW=Path(r"D:\raw data.zip"); PROC=Path(r"D:\processed.zip"); MODEL=ROOT/"artifacts/dmp_natural_motion_v9/model.npz"
COLS=("camera_elbow_angle_deg","camera_shoulder_flexion_deg","camera_shoulder_abduction_deg","camera_shoulder_rotation_proxy_deg")
ANGLE=("elbow_flexion","shoulder_flexion","shoulder_abduction","shoulder_rotation_proxy")

def interp(t,v,n=201):
    target=np.linspace(t[0],t[-1],n); return target,np.column_stack([np.interp(target,t,v[:,j]) for j in range(4)])
def metrics(q):
    deg=np.degrees(q); step=np.linalg.norm(np.diff(deg,axis=0),axis=1); split=int(round(.60*(len(q)-1)))
    dist=np.linalg.norm(deg-deg[0],axis=1); peak=float(np.max(dist)); end=float(dist[-1])
    windows=[]
    for a,b in zip((0,.2,.4,.6,.8),(.2,.4,.6,.8,1.0)):
        lo=int(round(a*(len(q)-1))); hi=int(round(b*(len(q)-1))); windows.append(float(np.sum(np.linalg.norm(np.diff(deg[lo:hi+1],axis=0),axis=1))))
    return {"path_length_deg":float(np.sum(step)),"late_path_fraction_after_60pct":float(np.sum(step[split:])/(np.sum(step)+1e-12)),"late_range_by_joint_deg":np.ptp(deg[split:],axis=0).tolist(),"start_end_distance_deg":end,"peak_distance_from_start_deg":peak,"return_fraction":float(1-end/(peak+1e-12)),"window_path_length_deg":windows}
def correlation(a,b):
    return float(np.mean([np.corrcoef(a[:,j],b[:,j])[0,1] if np.std(a[:,j])>1e-9 and np.std(b[:,j])>1e-9 else 0 for j in range(4)]))

demos,manifest=inspect_processed_archive(PROC,sample_count=201); split=participant_split(demos,seed=2026); train=[d for d in demos if split[d.participant]=="train"]
# PC1 quantiles select five central/diverse representatives without task outcome information.
x=np.stack([(d.trajectory_rad-d.trajectory_rad[0]).ravel() for d in train]); x=(x-x.mean(0))/(x.std(0)+1e-8); _,_,vh=np.linalg.svd(x,full_matrices=False); score=x@vh[0]; chosen=[]
for quantile in (.10,.30,.50,.70,.90):
    order=np.argsort(np.abs(score-np.quantile(score,quantile))); chosen.append(next(i for i in order if i not in chosen))
reps=[train[i] for i in chosen]
train_values=[d.trajectory_rad for d in train]; medoid=train_values[select_medoid(train_values)]; scale=np.maximum(np.ptp(np.stack(train_values),axis=(0,1)),np.radians(5)); aligned=align_to_reference([d.trajectory_rad for d in reps],medoid,scale,slope_constrained=True)
with np.load(MODEL,allow_pickle=False) as m: aggregate=np.asarray(m["reference_rad"]); v9=np.asarray(m["rollout_rad"]); vb=np.asarray(m["phase_boundaries"],int)

records=[]; trajectories={}; exact=[]
with zipfile.ZipFile(RAW) as rz, zipfile.ZipFile(PROC) as pz:
    rn=set(rz.namelist()); pn=set(pz.namelist())
    for rank,(demo,aligned_q) in enumerate(zip(reps,aligned,strict=True),1):
        raw_prefix=f"outputs/recordings/{demo.participant}/{demo.session}/"; proc_prefix=f"processed/{demo.participant}/{demo.session}/"
        raw=json.loads(rz.read(raw_prefix+"camera/pose.json")); points=[v for v in raw.get("data",[]) if "angles_deg" in v and all(k in v["angles_deg"] for k in ANGLE)]
        rt=np.asarray([v["time_s"] for v in points],float); rv=np.asarray([[v["angles_deg"][k] for k in ANGLE] for v in points],float); _,raw201=interp(rt,rv)
        rows=list(csv.DictReader(io.StringIO(pz.read(proc_prefix+"fused_state.csv").decode("utf-8-sig")))); rows=[r for r in rows if r.get("camera_arm_valid","").lower()=="true"]
        pt=np.asarray([float(r["time_s"]) for r in rows]); pv=np.asarray([[float(r[c]) for c in COLS] for r in rows]); _,proc201=interp(pt,pv)
        raw_q=np.radians(raw201); proc_q=np.radians(proc201); single=rollout_v9(fit_v9(proc_q,demo.duration_s,15,.01),proc_q)[0]
        trajectories[demo.session]={"original":raw_q,"processed":proc_q,"aligned":aligned_q,"single_dmp":single}
        common={int(v["host_monotonic_ns"]):np.asarray([v["angles_deg"][k] for k in ANGLE]) for v in points}; fused={int(r["timestamp_ns"]):np.asarray([float(r[c]) for c in COLS]) for r in rows}; shared=sorted(set(common)&set(fused)); delta=np.concatenate([common[t]-fused[t] for t in shared])
        exact.append(float(np.max(np.abs(delta))) if len(delta) else np.nan)
        trial=json.loads(rz.read(raw_prefix+"trial.json")); db=identify_phase_boundaries(demo)
        item={"selection_quantile":((.10,.30,.50,.70,.90)[rank-1]),"participant":demo.participant,"session":demo.session,"raw_observations":len(points),"raw_duration_s":float(rt[-1]-rt[0]),"processed_valid_observations":len(rows),"processed_duration_s":float(pt[-1]-pt[0]),"protocol_recording_seconds":trial.get("protocol",{}).get("recording_seconds"),"movement_end":trial.get("protocol",{}).get("movement_end"),"raw_processed_max_abs_difference_deg_at_shared_timestamps":float(np.max(np.abs(delta))),"phase_boundaries_percent":(100*db/(len(demo.trajectory_rad)-1)).tolist(),"stages":{}}
        for name,q in (("original",raw_q),("processed",proc_q),("dtw_aligned",aligned_q),("single_demo_dmp",single),("aggregate_reference",aggregate),("v9",v9)):
            item["stages"][name]={**metrics(q),"shape_correlation_to_original":correlation(q,raw_q),"joint_rmse_to_original_deg":float(np.degrees(np.sqrt(np.mean((q-raw_q)**2))))}
        records.append(item)

# Population effects: unaligned averaging versus aligned aggregate.
unaligned=np.mean(np.stack([d.trajectory_rad for d in demos]),axis=0)
population={"individual_processed_late_fraction_median":float(np.median([metrics(d.trajectory_rad)["late_path_fraction_after_60pct"] for d in demos])),"individual_processed_return_fraction_median":float(np.median([metrics(d.trajectory_rad)["return_fraction"] for d in demos])),"unaligned_population_mean":metrics(unaligned),"aligned_aggregate_reference":metrics(aggregate),"v9_rollout":metrics(v9),"unaligned_mean_to_aligned_aggregate_rmse_deg":float(np.degrees(np.sqrt(np.mean((unaligned-aggregate)**2))))}

# Affine mapping preservation and representative Cartesian paths.
mapped={s:{n:retargeted_actuator_trajectory(q) for n,q in stages.items()} for s,stages in trajectories.items()}
mapping=[]
for demo in reps:
    a=demo.trajectory_rad; b=retargeted_actuator_trajectory(a); mapping.append({"participant":demo.participant,"session":demo.session,"per_joint_delta_correlation":[float(np.corrcoef(np.diff(a[:,j]),np.diff(b[:,j]))[0,1]) for j in range(4)],"late_fraction_before":metrics(a)["late_path_fraction_after_60pct"],"late_fraction_after":metrics(b)["late_path_fraction_after_60pct"]})

result={"models_or_recordings_modified":False,"selection":"training-only PC1 motion-shape quantiles 10/30/50/70/90%; no cup/task outcome used","representatives":records,"population":population,"coordinate_mapping":mapping,"pipeline_findings":{"raw_to_processed":"identical four camera angle values at shared timestamps; processing archive does not alter them","loader":"removes invalid/duplicate samples and linearly resamples full camera time span to 201; calculated IMU overlap is not applied as trimming","phase_semantics":"pickup/placement are low wrist-speed proxies; no measured contact or return marker","aggregate":"equal-contribution mean after global constrained DTW","workspace_registration":False}}
(OUT/"pipeline_preservation.json").write_text(json.dumps(result,indent=2),encoding="utf-8")

# Five-by-four representative joint comparison.
fig,axes=plt.subplots(len(reps),4,figsize=(17,15),sharex=True)
colors={"original":"#777777","processed":"#2ca02c","aligned":"#9467bd","single_dmp":"#ff7f0e"}
for row,demo in enumerate(reps):
    stages=trajectories[demo.session]
    for j,ax in enumerate(axes[row]):
        for name,q in stages.items(): ax.plot(np.linspace(0,100,201),np.degrees(q[:,j]),label=name,color=colors[name],lw=1.2)
        ax.plot(np.linspace(0,100,201),np.degrees(aggregate[:,j]),label="aggregate",color="black",lw=1.5); ax.plot(np.linspace(0,100,201),np.degrees(v9[:,j]),label="V9",color="#1769aa",ls="--",lw=1.5); ax.axvline(60,color="red",alpha=.35); ax.grid(alpha=.2)
        if row==0: ax.set_title(CHANNELS[j].replace("_"," "))
        if j==0: ax.set_ylabel(f"{demo.participant}/{demo.session}\nangle (deg)")
axes[0,0].legend(ncol=3,fontsize=7); axes[-1,0].set_xlabel("progress (%)"); fig.tight_layout(); fig.savefig(OUT/"representative_joint_pipeline.png",dpi=170); plt.close(fig)

# Activity retention summary.
labels=["original","processed","dtw aligned","single DMP","aggregate","V9"]; vals=[]; returns=[]
for key in ("original","processed","dtw_aligned","single_demo_dmp"):
    vals.append(np.median([r["stages"][key]["late_path_fraction_after_60pct"] for r in records])); returns.append(np.median([r["stages"][key]["return_fraction"] for r in records]))
vals += [population["aligned_aggregate_reference"]["late_path_fraction_after_60pct"],population["v9_rollout"]["late_path_fraction_after_60pct"]]; returns += [population["aligned_aggregate_reference"]["return_fraction"],population["v9_rollout"]["return_fraction"]]
fig,axes=plt.subplots(1,2,figsize=(12,4)); axes[0].bar(labels,np.asarray(vals)*100); axes[0].set_ylabel("motion after 60% (% of path length)"); axes[1].bar(labels,np.asarray(returns)*100); axes[1].set_ylabel("return fraction toward start (%)"); [ax.tick_params(axis="x",rotation=35) for ax in axes]; fig.tight_layout(); fig.savefig(OUT/"pipeline_motion_preservation_summary.png",dpi=180); plt.close(fig)

# Robot-FK comparison; only a coordinate-mapping diagnostic, not calibrated human workspace.
k=_SceneKinematics()
try:
    fig=plt.figure(figsize=(15,9))
    for row,demo in enumerate(reps):
        ax=fig.add_subplot(2,3,row+1,projection="3d")
        for name,q in trajectories[demo.session].items(): ax.plot(*k.positions(q).T,label=name,lw=1)
        ax.plot(*k.positions(aggregate).T,label="aggregate",color="black",lw=1.6); ax.plot(*k.positions(v9).T,label="V9",color="#1769aa",ls="--",lw=1.6); ax.set_title(f"{demo.participant}/{demo.session}")
        if row==0: ax.legend(fontsize=6)
finally: k.close()
fig.tight_layout(); fig.savefig(OUT/"representative_cartesian_pipeline.png",dpi=170); plt.close(fig)
print(json.dumps({"representatives":[(r['participant'],r['session']) for r in records],"population":population,"raw_processed_max_deg":max(exact)},indent=2))
