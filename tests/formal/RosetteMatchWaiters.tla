------------------------ MODULE RosetteMatchWaiters ------------------------
\* SPDX-FileCopyrightText: 2026 Centered Solutions, LLC
\* SPDX-License-Identifier: Apache-2.0
(***************************************************************************)
(* The proxy pool the local endpoints share and the matches that wait for *)
(* it (src/rtps/proxy_pool.cpp, endpoint_match_table.cpp "Waiting         *)
(* matches", docs/design/shared_proxy_pools.md). A pair is a local        *)
(* endpoint and one remote endpoint that matches it. The model follows    *)
(* the code:                                                               *)
(*                                                                         *)
(*  - Admission (ProxyPool::may_bind()): a pair binds when its endpoint is *)
(*    below its cap, and below its floor or with an unpromised proxy free. *)
(*  - Report (EndpointMatchTable::report()): a new pair binds unless it    *)
(*    may not or an older waiting pair may; then it waits, in ticket       *)
(*    order, or, with MaxWaiting pairs waiting, is turned away with no     *)
(*    record.                                                              *)
(*  - Unmatch: a released proxy or record makes a rebind due (rebind_due_) *)
(*    and sets room_freed_. The tick binds the oldest waiting pair that    *)
(*    may bind (match_oldest_waiting()).                                   *)
(*                                                                         *)
(* TurnedAway is Rosette's choice for the pairs without a record:          *)
(* "rescan", the tick walks them once room is freed and none waits that    *)
(* may bind (rescan_unrecorded()); "forget", nothing does.                 *)
(*                                                                         *)
(* Every environment event draws on Events, so a behavior goes quiet.      *)
(***************************************************************************)
EXTENDS Naturals, Sequences, FiniteSets

CONSTANTS
    Endpoints,    \* Local endpoints.
    Remotes,      \* Remote endpoints; each matches every local one.
    Floor, Cap,   \* Of every endpoint.
    Capacity,     \* Proxies in the pool.
    MaxWaiting,   \* RTPS_MAX_WAITING_MATCHES.
    Events,       \* Announcements and withdrawals in a behavior.
    TurnedAway    \* "rescan" or "forget".

ASSUME TurnedAway \in {"rescan", "forget"}
ASSUME Cardinality(Endpoints) * Floor <= Capacity /\ Floor <= Cap

Pairs == Endpoints \X Remotes

VARIABLES
    known,       \* Pairs whose two endpoints exist.
    bound,       \* Pairs holding a proxy.
    waiting,     \* Waiting pairs, oldest ticket first.
    rebindDue,   \* rebind_due_.
    turnedAway,  \* turned_away_.
    roomFreed,   \* room_freed_.
    events

vars == <<known, bound, waiting, rebindDue, turnedAway, roomFreed, events>>

Range(s) == {s[i] : i \in 1..Len(s)}
Count(e) == Cardinality({p \in bound : p[1] = e})
Free == Capacity - Cardinality(bound)
Reserved ==
    LET short(e) == IF Count(e) < Floor THEN Floor - Count(e) ELSE 0
        RECURSIVE Sum(_)
        Sum(S) == IF S = {} THEN 0
                  ELSE LET e == CHOOSE x \in S : TRUE IN short(e) + Sum(S \ {e})
    IN Sum(Endpoints)

MayBind(p) ==
    /\ Count(p[1]) < Cap
    /\ Free > 0
    /\ Count(p[1]) < Floor \/ Free > Reserved

Init ==
    /\ known = {} /\ bound = {} /\ waiting = <<>>
    /\ rebindDue = FALSE /\ turnedAway = FALSE /\ roomFreed = FALSE
    /\ events = Events

OldestBindable == {i \in 1..Len(waiting) :
                      /\ MayBind(waiting[i])
                      /\ \A j \in 1..(i - 1) : ~MayBind(waiting[j])}

\* EndpointMatchTable::report(p), for a pair without a record.
Report(p) ==
    IF OldestBindable = {} /\ MayBind(p)
    THEN bound' = bound \cup {p} /\ UNCHANGED <<waiting, turnedAway>>
    ELSE /\ IF Len(waiting) < MaxWaiting
            THEN waiting' = Append(waiting, p) /\ UNCHANGED turnedAway
            ELSE turnedAway' = TRUE /\ UNCHANGED waiting
         /\ UNCHANGED bound

(***************************************************************************)
(* The environment.                                                         *)
(***************************************************************************)
Spend == events > 0 /\ events' = events - 1

Announce(p) ==
    /\ p \notin known
    /\ Spend
    /\ known' = known \cup {p}
    /\ Report(p)
    /\ UNCHANGED <<rebindDue, roomFreed>>

Withdraw(p) ==
    /\ p \in known
    /\ Spend
    /\ known' = known \ {p}
    /\ bound' = bound \ {p}
    /\ waiting' = SelectSeq(waiting, LAMBDA q : q # p)
    /\ LET recorded == p \in bound \cup Range(waiting)
       IN /\ rebindDue' = (rebindDue \/ recorded)
          /\ roomFreed' = (roomFreed \/ recorded)
    /\ UNCHANGED turnedAway

(***************************************************************************)
(* The tick.                                                                *)
(***************************************************************************)
\* match_oldest_waiting(): binds one pair, and stays due while it binds.
Rebind ==
    /\ rebindDue
    /\ IF OldestBindable = {}
       THEN rebindDue' = FALSE /\ UNCHANGED <<bound, waiting, roomFreed>>
       ELSE LET p == waiting[CHOOSE i \in OldestBindable : TRUE]
            IN /\ bound' = bound \cup {p}
               /\ waiting' = SelectSeq(waiting, LAMBDA q : q # p)
               /\ roomFreed' = TRUE
               /\ UNCHANGED rebindDue
    /\ UNCHANGED <<known, turnedAway, events>>

\* rescan_unrecorded(), one pair at a time; the walk ends with none left to record.
Unrecorded == {p \in known : p \notin bound \cup Range(waiting)}
Rescan ==
    /\ TurnedAway = "rescan"
    /\ ~rebindDue /\ turnedAway /\ roomFreed
    /\ IF Unrecorded = {} \/ (Len(waiting) >= MaxWaiting
                              /\ (OldestBindable # {} \/ \A p \in Unrecorded : ~MayBind(p)))
       THEN /\ turnedAway' = (Unrecorded # {})
            /\ roomFreed' = FALSE
            /\ UNCHANGED <<bound, waiting>>
       ELSE \E p \in Unrecorded :
            /\ Len(waiting) < MaxWaiting \/ (OldestBindable = {} /\ MayBind(p))
            /\ Report(p)
            /\ UNCHANGED roomFreed
    /\ UNCHANGED <<known, rebindDue, events>>

Next == Rebind \/ Rescan \/ \E p \in Pairs : Announce(p) \/ Withdraw(p)

Spec == Init /\ [][Next]_vars
\* Both steps of a tick run on every pass.
FairSpec == Spec /\ WF_vars(Rebind) /\ WF_vars(Rescan)

(***************************************************************************)
(* Properties.                                                             *)
(***************************************************************************)
TypeOK ==
    /\ bound \subseteq known /\ Range(waiting) \subseteq known
    /\ bound \cap Range(waiting) = {}
    /\ Len(waiting) <= MaxWaiting

\* A floor is a promise: the pool always has the proxies it still owes.
FloorsHeld == Free >= Reserved
CapsHeld == \A e \in Endpoints : Count(e) <= Cap

\* Once the network is quiet, no match is left without a proxy the pool has for it.
NoneStranded == <>[](\A p \in known \ bound : ~MayBind(p))

=============================================================================
