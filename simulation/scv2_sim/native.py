"""Bindings to the same HAL-free C learner, PI and packet policy used by STM32.

No algorithm source is copied into the dashboard. Build the host DLL using
simulation/build-policy-test.ps1 before running native experiments/packaging.
"""
import ctypes as ct
import hashlib
import json
from pathlib import Path

import numpy as np

from .model import WeightedLearner

F4 = ct.c_float * 4
F11 = ct.c_float * 11
D11 = ct.c_double * 11
Matrix = F4 * 4


class Information(ct.Structure):
    _fields_ = [('matrix', Matrix), ('rhs', F4)]


class Core(ct.Structure):
    _fields_ = [('theta', F4), ('prior', F4), ('fit', Information),
        ('excitation', (ct.c_float*3)*2), ('windows', ct.c_uint32*2),
        ('accepted', ct.c_uint32), ('rejected', ct.c_uint32),
        ('anchor_totals', D11), ('anchor_energy', ct.c_float),
        ('anchor_ms', ct.c_uint32), ('anchor_valid', ct.c_bool),
        ('last_sigma', ct.c_float), ('last_weight', ct.c_float),
        ('last_residual', ct.c_float), ('rejection', ct.c_uint32),
        ('window_ms', ct.c_uint32)]+[(n,ct.c_float) for n in
        ('capacity','quantum','sensor_rms','correlation_s','delay_s','max_sigma_a',
         'min_on_s','max_offset','offset_step','gain_excitation')]


class Pi(ct.Structure):
    _fields_ = [(n,ct.c_float) for n in ('z','trim','kp','ki','target','limit')]+[('recovering',ct.c_bool),('enabled',ct.c_bool)]


class Packet(ct.Structure):
    _fields_ = [('budget',ct.c_float),('trim',ct.c_float),('phase',ct.c_uint32),
                ('active',ct.c_bool),('feedback',ct.c_bool)]


_lib = None


def library():
    global _lib
    if _lib is None:
        folder=Path(__file__).parent
        hashes=json.loads((folder/'native_source_hashes.json').read_text())
        root=folder.parents[1]
        if (root/'Core').exists():
            for name,digest in hashes.items():
                if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:
                    raise RuntimeError('Native controller is stale; run simulation/build-policy-test.ps1')
        _lib=ct.CDLL(str(folder/'scv2_native.dll'))
        _lib.ScapAdaptiveCore_Size.restype=ct.c_uint32
        if _lib.ScapAdaptiveCore_Size()!=ct.sizeof(Core):
            raise RuntimeError('Native controller ABI size mismatch')
        _lib.ScapAdaptiveCore_Init.argtypes=[ct.POINTER(Core)]
        _lib.ScapAdaptiveCore_Observe.argtypes=[ct.POINTER(Core),ct.c_uint32,ct.c_float,ct.POINTER(ct.c_double),ct.c_bool]
        _lib.ScapAdaptiveCore_Observe.restype=ct.c_bool
        _lib.ScapAdaptiveCore_Validate.argtypes=[ct.POINTER(Core)]
        _lib.ScapAdaptiveCore_Validate.restype=ct.c_bool
        _lib.ScapEnergyPi_Init.argtypes=[ct.POINTER(Pi)]+[ct.c_float]*4
        _lib.ScapEnergyPi_SetEnabled.argtypes=[ct.POINTER(Pi),ct.c_bool]
        _lib.ScapEnergyPi_Preview.argtypes=[ct.POINTER(Pi),ct.c_float]
        _lib.ScapEnergyPi_Preview.restype=ct.c_float
        _lib.ScapEnergyPi_Observe.argtypes=[ct.POINTER(Pi),ct.c_float,ct.c_float,ct.c_bool,ct.c_bool]
        _lib.ScapEnergyPi_Hold.argtypes=[ct.POINTER(Pi),ct.c_float]
        _lib.ScapPowerPolicy_Packets.argtypes=[ct.c_bool]*5+[ct.c_float]
        _lib.ScapPowerPolicy_Packets.restype=Packet
    return _lib


def packet_policy(bus_healthy,seen,fresh,enabled=True,energy_disabled=False,budget=50.):
    return library().ScapPowerPolicy_Packets(bus_healthy,seen,fresh,enabled,energy_disabled,budget)


class NativeWeightedLearner(WeightedLearner):
    """Python reference state/export API, with all fitting performed in C."""
    @property
    def anchor(self): return getattr(self,'_anchor',None)

    @anchor.setter
    def anchor(self,value):
        self._anchor=value
        if value is None and hasattr(self,'core'): self.core.anchor_valid=False

    def __init__(self,cfg):
        super().__init__(cfg)
        self.condition=None
        self.lib=library(); self.core=Core(); self.lib.ScapAdaptiveCore_Init(ct.byref(self.core))
        s=self.core
        for i,v in enumerate((self.gain[0],self.offset[0],self.gain[1],self.offset[1])):s.theta[i]=v
        for i in range(4):
            s.prior[i]=self.prior[i]; s.fit.rhs[i]=self.rhs[i]
            for j in range(4):s.fit.matrix[i][j]=self.info[i,j]
        for d in (0,1):
            s.windows[d]=int(self.windows[d])
            for k in range(3):s.excitation[d][k]=self.excitation[d,k]
        s.accepted=self.accepted
        s.window_ms=round(cfg.window*1000)
        for key,value in dict(capacity=cfg.buffer_capacity,quantum=cfg.referee_quantum,
            sensor_rms=cfg.observer_sensor_rms_W,correlation_s=cfg.observer_noise_correlation_s,
            delay_s=cfg.observer_delay_uncertainty_s,max_sigma_a=cfg.observer_max_sigma_A,
            min_on_s=cfg.observer_min_on_s,max_offset=cfg.max_offset,
            offset_step=cfg.max_offset_step,gain_excitation=cfg.gain_excitation_std).items():setattr(s,key,value)
        if not self.lib.ScapAdaptiveCore_Validate(ct.byref(s)):raise ValueError('Invalid native checkpoint')

    def observe(self,time,energy,totals):
        s=self.core; previous=s.rejected
        changed=bool(self.lib.ScapAdaptiveCore_Observe(ct.byref(s),round(time*1000)&0xffffffff,
            energy,D11(*totals),self.cfg.learn_gain))
        if s.anchor_valid:self._anchor=(s.anchor_ms*.001,s.anchor_energy,np.array(s.anchor_totals))
        else:self._anchor=None
        self.gain[:]=[s.theta[0],s.theta[2]]; self.offset[:]=[s.theta[1],s.theta[3]]
        self.windows[:]=s.windows; self.accepted=int(s.accepted); self.rejected=int(s.rejected)
        self.info[:]=s.fit.matrix; self.rhs[:]=s.fit.rhs; self.excitation[:]=s.excitation
        self.last_weight=s.last_weight; self.last_sigma=s.last_sigma; self.last_residual=s.last_residual
        if s.rejected!=previous:
            reason={1:'unknown_input',2:'energy_rail',3:'insufficient_on_time',4:'too_uncertain',5:'solve'}[s.rejection]
            self.reasons[reason]=self.reasons.get(reason,0)+1
        return changed


class NativeEnergyPI:
    def __init__(self,cfg):
        self.cfg=cfg; self.lib=library();self.core=Pi();self.suspended=False
        self.lib.ScapEnergyPi_Init(ct.byref(self.core),cfg.kp,cfg.ki,cfg.target_energy,cfg.pi_limit)

    z=property(lambda s:s.core.z,lambda s,v:setattr(s.core,'z',v))
    trim=property(lambda s:s.core.trim,lambda s,v:setattr(s.core,'trim',v))
    was_stale=property(lambda s:s.core.recovering,lambda s,v:setattr(s.core,'recovering',v))

    def preview(self,energy):return float(self.lib.ScapEnergyPi_Preview(ct.byref(self.core),energy))

    def observation(self,energy,dt,enabled,controllable=True):
        self.suspended=not controllable
        self.lib.ScapEnergyPi_Observe(ct.byref(self.core),energy,dt,enabled,controllable)

    def stale(self):self.core.recovering=True
