"""
Hierarchical L1-L4 Preference Memory Store grounded in Cognitive Memory Taxonomy
(Atkinson & Shiffrin 1968; Tulving 1972; Squire 2004; Sumers et al. CoALA TMLR 2024;
Park et al. Generative Agents UIST 2023).

Memory Hierarchy:
- L0 (Working Memory): OnlineEncounterLogger buffer (in encounter_logger.py).
- L1 (Episodic Memory): Persistent per-encounter log with recency/importance/relevance
  retrieval (supports optional ChromaDB collection or built-in JSONL vector/metadata store).
- L2/L3 (Context-Specific Semantic Memory): Per-(user_id, context_tag) preference estimate
  (d_hat, v_hat), confidence, probe counter, and direction-specific rollback audit state.
- L4 (Person-Level Identity Prior): Aggregated person-level preference representation enabling
  cold-start transfer to unseen spatial contexts (fixes Review Issue S7).
"""

from dataclasses import dataclass, field, asdict
import json
import math
import os
from typing import Dict, List, Optional, Tuple, Any

from comfort_signals.profiles import LITERATURE_PROFILES
from .encounter_logger import EncounterRecord


DEFAULT_PRIOR_D = LITERATURE_PROFILES["lit_stranger"].d_pref          # 1.35 m (conservative elder-care prior)
DEFAULT_PRIOR_V = LITERATURE_PROFILES["lit_stranger"].v_max_approach  # 0.25 m/s


@dataclass
class UserContextSemanticRecord:
    """L2/L3 Semantic preference state for a specific (user_id, context_tag)."""
    user_id: str
    context_tag: str
    d_hat: float = DEFAULT_PRIOR_D
    v_hat: float = DEFAULT_PRIOR_V
    confidence: float = 0.0
    fragile: bool = False
    initialized_from_l4: bool = False

    encounter_count: int = 0
    unconstrained_count: int = 0
    probe_index: int = 0
    update_count: int = 0
    rollback_count: int = 0
    last_update_seq: int = 0

    # Direction-specific verification & rollback tracking (fixes Review Issue S5)
    pending_verification: bool = False
    last_update_dir: str = "none"      # "relax" | "tighten" | "none"
    last_update_axis: str = "none"     # "d" | "v" | "both" | "none"
    pre_update_d_hat: float = DEFAULT_PRIOR_D
    pre_update_v_hat: float = DEFAULT_PRIOR_V
    pre_update_reaction_rate: float = 0.0
    post_update_encounters: int = 0
    post_update_reactions: int = 0
    verify_window_k: int = 4

    # Temporary cooldown after a relax-rollback to prevent oscillation
    relax_cooldown_d: int = 0
    relax_cooldown_v: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class UserIdentitySemanticRecord:
    """L4 Person-level semantic identity record for cold-start transfer across contexts."""
    user_id: str
    culture_prior_key: str = "lit_stranger"
    d_prior: float = DEFAULT_PRIOR_D
    v_prior: float = DEFAULT_PRIOR_V
    fragile: bool = False
    d_person_est: float = DEFAULT_PRIOR_D
    v_person_est: float = DEFAULT_PRIOR_V
    total_unconstrained_encounters: int = 0
    known_contexts: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


class L1EpisodicStore:
    """
    L1 Episodic Encounter Memory.
    Uses ChromaDB when installed & requested (`backend='chromadb'`), or a deterministic
    in-memory / JSONL store with Generative-Agents (recency + importance + relevance) retrieval.
    """

    def __init__(
        self,
        persist_path: Optional[str] = None,
        use_chromadb_if_available: bool = False,
    ):
        self.persist_path = persist_path
        self._episodes: List[Dict[str, Any]] = []
        self._seq: int = 0
        self._chroma_collection = None

        if use_chromadb_if_available:
            try:
                import chromadb  # type: ignore
                client = (
                    chromadb.PersistentClient(path=os.path.join(persist_path, "chroma_l1"))
                    if persist_path
                    else chromadb.Client()
                )
                self._chroma_collection = client.get_or_create_collection(name="l1_social_encounters")
            except Exception:
                self._chroma_collection = None

    def clear(self) -> None:
        self._episodes.clear()
        self._seq = 0

    @staticmethod
    def summarize_record(rec: EncounterRecord) -> str:
        status = "reacted (" + ",".join(rec.reaction_cues) + ")" if rec.observed_reaction else "calm"
        constr = f"constrained({rec.bottleneck_name})" if rec.is_constrained else "unconstrained"
        return (
            f"User={rec.observed_user_id} (rel={rec.id_reliable}, conf={rec.id_confidence:.2f}) "
            f"ctx={rec.context_tag} [{constr}] d_min={rec.d_min_m:.2f}m "
            f"v_close={rec.v_close_max_mps:.2f}m/s -> {status}"
        )

    def add_encounter(
        self,
        rec: EncounterRecord,
        commanded_d_hat: float,
        commanded_v_hat: float,
        was_probe: bool = False,
        probe_axis: str = "none",
    ) -> Dict[str, Any]:
        self._seq += 1
        entry = {
            "seq": self._seq,
            "summary": self.summarize_record(rec),
            "commanded_d_hat": round(commanded_d_hat, 4),
            "commanded_v_hat": round(commanded_v_hat, 4),
            "was_probe": bool(was_probe),
            "probe_axis": probe_axis,
            **rec.to_dict(),
        }
        self._episodes.append(entry)

        if self.persist_path:
            os.makedirs(self.persist_path, exist_ok=True)
            jsonl_file = os.path.join(self.persist_path, "l1_episodes.jsonl")
            with open(jsonl_file, "a") as f:
                f.write(json.dumps(entry) + "\n")

        if self._chroma_collection is not None:
            try:
                self._chroma_collection.add(
                    ids=[f"seq_{self._seq:06d}"],
                    documents=[entry["summary"]],
                    metadatas=[{
                        "user_id": rec.observed_user_id,
                        "context_tag": rec.context_tag,
                        "is_constrained": rec.is_constrained,
                        "id_reliable": rec.id_reliable,
                        "observed_reaction": rec.observed_reaction,
                        "d_min_m": rec.d_min_m,
                        "v_close_max_mps": rec.v_close_max_mps,
                        "seq": self._seq,
                    }],
                )
            except Exception:
                pass

        return entry

    def query_recent_unconstrained(
        self,
        user_id: str,
        context_tag: Optional[str] = None,
        window_w: int = 8,
    ) -> List[Dict[str, Any]]:
        matches = [
            e for e in self._episodes
            if e["observed_user_id"] == user_id
            and e["id_reliable"]
            and not e["is_constrained"]
            and (context_tag is None or e["context_tag"] == context_tag)
        ]
        return matches[-window_w:] if window_w > 0 else matches

    def retrieve_generative(
        self,
        user_id: str,
        context_tag: str,
        top_k: int = 8,
        recency_decay: float = 0.92,
    ) -> List[Dict[str, Any]]:
        """
        Generative-Agents-style episodic retrieval scoring each reliable memory by
        recency + importance (reaction or informative probe) + context relevance.
        """
        candidates = [
            e for e in self._episodes
            if e["observed_user_id"] == user_id and e["id_reliable"] and not e["is_constrained"]
        ]
        if not candidates:
            return []

        max_seq = self._seq
        scored = []
        for e in candidates:
            age = max(0, max_seq - e["seq"])
            recency = recency_decay ** age
            importance = 1.0 if e["observed_reaction"] else (0.75 if e["was_probe"] else 0.45)
            relevance = 1.0 if e["context_tag"] == context_tag else 0.55
            score = 0.45 * recency + 0.30 * importance + 0.25 * relevance
            scored.append((score, e["seq"], e))

        scored.sort(key=lambda t: (t[0], t[1]), reverse=True)
        selected = [t[2] for t in scored[:top_k]]
        selected.sort(key=lambda x: x["seq"])
        return selected

    @property
    def all_episodes(self) -> List[Dict[str, Any]]:
        return list(self._episodes)


class HierarchicalSocialMemory:
    """
    Unified L1-L4 Social Preference Memory Manager.
    Supports clean ablations:
    - enable_l3_context=False -> L2 user-only memory (merges all contexts into 'global')
    - enable_l4_transfer=False -> L1-L3 without cold-start transfer across unseen contexts
    - Full -> L1 + L3 + L4 with cold-start shrinkage transfer
    """

    def __init__(
        self,
        persist_path: Optional[str] = None,
        enable_l3_context: bool = True,
        enable_l4_transfer: bool = True,
        default_d_prior: float = DEFAULT_PRIOR_D,
        default_v_prior: float = DEFAULT_PRIOR_V,
        l4_new_context_margin_d: float = 0.04,
        l4_new_context_margin_v: float = 0.02,
    ):
        self.l1 = L1EpisodicStore(persist_path=persist_path)
        self.enable_l3_context = enable_l3_context
        self.enable_l4_transfer = enable_l4_transfer
        self.default_d_prior = default_d_prior
        self.default_v_prior = default_v_prior
        self.l4_new_context_margin_d = l4_new_context_margin_d
        self.l4_new_context_margin_v = l4_new_context_margin_v

        self.l3_records: Dict[Tuple[str, str], UserContextSemanticRecord] = {}
        self.l4_identities: Dict[str, UserIdentitySemanticRecord] = {}

    def reset(self) -> None:
        self.l1.clear()
        self.l3_records.clear()
        self.l4_identities.clear()

    def _effective_context(self, context_tag: str) -> str:
        return context_tag if self.enable_l3_context else "global"

    def enroll_resident_prior(
        self,
        user_id: str,
        culture_prior_key: str = "lit_stranger",
        fragile: bool = False,
        d_prior_override: Optional[float] = None,
        v_prior_override: Optional[float] = None,
    ) -> UserIdentitySemanticRecord:
        """Optional enrollment of intake demographic/cultural prior & fragility flag in L4."""
        prof = LITERATURE_PROFILES.get(culture_prior_key, LITERATURE_PROFILES["lit_stranger"])
        d0 = float(d_prior_override if d_prior_override is not None else prof.d_pref)
        v0 = float(v_prior_override if v_prior_override is not None else prof.v_max_approach)
        rec = UserIdentitySemanticRecord(
            user_id=user_id,
            culture_prior_key=culture_prior_key,
            d_prior=d0,
            v_prior=v0,
            fragile=bool(fragile),
            d_person_est=d0,
            v_person_est=v0,
        )
        self.l4_identities[user_id] = rec
        return rec

    def get_or_create_l4(self, user_id: str) -> UserIdentitySemanticRecord:
        if user_id not in self.l4_identities:
            self.l4_identities[user_id] = UserIdentitySemanticRecord(
                user_id=user_id,
                d_prior=self.default_d_prior,
                v_prior=self.default_v_prior,
                d_person_est=self.default_d_prior,
                v_person_est=self.default_v_prior,
            )
        return self.l4_identities[user_id]

    def get_or_create_context_record(
        self,
        user_id: str,
        context_tag: str,
    ) -> UserContextSemanticRecord:
        eff_ctx = self._effective_context(context_tag)
        key = (user_id, eff_ctx)
        if key in self.l3_records:
            return self.l3_records[key]

        l4 = self.get_or_create_l4(user_id)
        d_init = l4.d_prior
        v_init = l4.v_prior
        used_l4 = False

        # L4 Cold-Start Transfer when resident has been observed in at least one other context
        if (
            self.enable_l4_transfer
            and l4.total_unconstrained_encounters >= 2
            and len(l4.known_contexts) >= 1
        ):
            n = l4.total_unconstrained_encounters
            w = n / (n + 3.0)  # Empirical-Bayes shrinkage weight
            d_trans = min(1.45, l4.d_person_est + self.l4_new_context_margin_d)
            v_trans = max(0.18, l4.v_person_est - self.l4_new_context_margin_v)
            d_init = round(w * d_trans + (1.0 - w) * l4.d_prior, 4)
            v_init = round(w * v_trans + (1.0 - w) * l4.v_prior, 4)
            used_l4 = True

        ctx_rec = UserContextSemanticRecord(
            user_id=user_id,
            context_tag=eff_ctx,
            d_hat=d_init,
            v_hat=v_init,
            confidence=0.35 if used_l4 else 0.0,
            fragile=l4.fragile,
            initialized_from_l4=used_l4,
            pre_update_d_hat=d_init,
            pre_update_v_hat=v_init,
        )
        self.l3_records[key] = ctx_rec
        return ctx_rec

    def refresh_l4_aggregate(self, user_id: str) -> None:
        """Recomputes person-level L4 estimate from confidence-weighted L3 context records."""
        l4 = self.get_or_create_l4(user_id)
        ctx_recs = [
            r for (uid, _), r in self.l3_records.items()
            if uid == user_id and r.unconstrained_count > 0
        ]
        if not ctx_recs:
            return

        total_w = 0.0
        sum_d = 0.0
        sum_v = 0.0
        total_n = 0
        known = []
        for r in ctx_recs:
            w = max(0.2, float(r.unconstrained_count))
            sum_d += w * r.d_hat
            sum_v += w * r.v_hat
            total_w += w
            total_n += r.unconstrained_count
            known.append(r.context_tag)

        l4.d_person_est = round(sum_d / total_w, 4)
        l4.v_person_est = round(sum_v / total_w, 4)
        l4.total_unconstrained_encounters = total_n
        l4.known_contexts = sorted(set(known))

    def export_memory_lookup(self, context_tag: str = "corridor") -> Dict[str, Tuple[float, float]]:
        """Exports {user_id: (d_hat, v_hat)} for active runtime lookup."""
        out: Dict[str, Tuple[float, float]] = {}
        for uid in self.l4_identities:
            rec = self.get_or_create_context_record(uid, context_tag)
            out[uid] = (rec.d_hat, rec.v_hat)
        return out
