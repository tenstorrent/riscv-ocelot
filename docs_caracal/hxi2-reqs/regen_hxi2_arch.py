import re,yaml
R="/proj_risc/user_dev/ading/chipyard_current/chipyard_try/generators/boom/"
rst=open(R+"docs_caracal/src/hxi2.rst").read()
norm=lambda s:re.sub(r"\s+"," ",s)
old=yaml.safe_load(open(R+"docs_caracal/hxi2-reqs/spec-hxi2.yaml"))
H={'P':("hxi2-params","Configuration and parameters"),'I':("hxi2-identity","The ``numHxi = 1`` identity argument"),'S':("hxi2-steer","Steering and decode"),'E':("hxi2-egs","Element-group alignment of ``vl`` and ``vstart``"),'M':("hxi2-emul","Per-source EMUL"),'Q':("hxi2-iq","Port steering in the shared issue queue"),'T':("hxi2-iq-tradeoff","Why a dedicated queue was rejected"),'H':("hxi2-port","Per-port host: tags, credits, kill"),'V':("hxi2-vrf","VRF ports and operand delivery"),'C':("hxi2-complete","Completion: group-done, ROB clear, flags"),'K':("hxi2-contract","The port-1 coprocessor contract"),'O':("hxi2-order","Ordering with memory and across ports"),'L':("hxi2-live","Deadlock and liveness analysis"),'N':("hxi2-nodes","Node-change list and regeneration order")}
byhead={h:k for k,(a,h) in H.items()}
G=old['groups']; G['d']='port steering in the shared issue queue'
drop=set("a8 c7 c8 c10 d7 d10 d11 d18 e11 e16 j1 a3 a4 a7 a8 a10 a11 a12 a13 b7 b8 b9 b13 b21 c8 c11 d1 d2 d3 d4 d5 d6 d7 d8 d9 d10 d11 d12 d13 d14 d15 d16 d17 d18 d19 d20 e11 e12 i4 i5 i6 j3".split())
Rq=[]
for q in old['reqs']:
    i=q['id'].split('.')[1]
    if i in drop: continue
    sec=byhead.get(q['source']['heading'])
    if sec is None: sec='T'
    Rq.append((i,q['kind'],sec,re.search(r"Owner node: (.*)\.",q['notes']).group(1),q['statement'].strip(),q['source']['quote'].strip()))
def r(i,k,s,o,st,q): Rq.append((i,k,s,o,st,q))
r('a3','function','P','VectorParams','IQ_SZ and FC_SZ must not change.',"No ungated constant changes.")
r('a4','structure','I','ScalarOpConstants','FC_HXI1 must be an alias of FC_FDV.',"``FC_HXI1`` is an alias of the existing ``FC_FDV`` (7)")
r('a7','function','P','VecIssueUnit','The iq_v_alu grant width must remain exactly 1.',"must remain exactly 1 (one grant per cycle serves both ports)")
r('a11','structure','I','VectorParams','Derived counts must evaluate to 3, 3, 9 and 1 + lsuWidth at numHxi = 1.',"evaluate to 3, 3, 9 and ``1 + lsuWidth``")
r('a13','function','I','VecDecode','At numHxi = 1 opcode 0x77 must remain illegal.',"With ``numHxi = 1`` the opcode 0x77 stays illegal")
r('b7','function','S','VCryptoDecode','A port-1 uop must set is_vec, iq_type(IQ_V_ALU), hxi_id 1 and fu_code(FC_HXI1) with FC_ALU clear.',"A recognized port-1 uop sets ``is_vec``, ``dst_rtype = RT_VEC``, ``iq_type(IQ_V_ALU)``, ``hxi_id = 1`` and ``fu_code(FC_HXI1)`` with ``fu_code(FC_ALU)`` clear.")
r('b8','structure','S','MicroOp','MicroOp must carry a 1-bit hxi_id, elaborated only when usingRVV and usingHxi2.',"``hxi_id`` is a 1-bit MicroOp field next to ``is_vec``")
r('b9','function','S','VCryptoDecode','Every non-port-1 vector uop must have hxi_id 0.',"Every other vector uop has ``hxi_id = 0``.")
r('b13','function','S','VCryptoDecode','lrs1 must be read only for Zvkb .vx.',"The scalar source ``lrs1`` is read only for Zvkb ``.vx``")
r('c11','function','M','VecMapTable','v_vs2_single must never be set on a port-0 uop.',"is never set on a port-0 uop")
r('d1','function','Q','VecPipeline','Port-1 uops must be dispatched to the shared IQ_V_ALU with no dispatch, IQ_SZ or IssueParams change.',"Port 1 has no queue of its own.")
r('d2','interface','Q','VecPipeline','iq_v_alu.fu_types(0) must be the concatenation of the FC_ALU bit from cii and the FC_HXI1 bit from cii1.',"the ``FC_ALU`` bit is ``cii.fu_types`` and the ``FC_HXI1`` bit is ``cii1.fu_types``")
r('d3','timing','Q','VecCiiIssue','Each port must advertise its FC bit only with an issue credit and a free tag, from a registered gate exact to the beat.',"from a registered gate exact to the beat")
r('d4','function','Q','VecCiiIssue','Port 0 credit must never advertise FC_HXI1.',"Port 0's credit never advertises ``FC_HXI1`` and the converse.")
r('d5','function','Q','VecPipeline','Host k must accept a grant only when hxi_id equals k.',"host ``k`` accepts it only when ``hxi_id == k``")
r('d6','function','Q','VecPipeline','The scalar, FP, pvl and CSR read requests must be shared and muxed between the hosts, with the response broadcast.',"so the request is the OR (a mux) of the two hosts' requests and the response is broadcast")
r('d12','function','Q','VecRenameSpace','is_hxi must be is_vec && iq_type(IQ_V_ALU) && !hxi_id when usingHxi2.',"``is_hxi`` in ``VecRenameSpace`` is ``is_vec && iq_type(IQ_V_ALU) && !hxi_id`` when ``usingHxi2``")
r('d13','function','Q','VecCiiIssue','The port-1 issue packet must carry src_reuse_hint 0.',"The issue packet carries ``src_reuse_hint = 0`` on port 1.")
r('d14','function','Q','VecIssueUnit','Without srcReuse an entry must be eligible for grant only if its port advertises.',"the oldest eligible entry issues, and an entry is eligible for grant only if its port advertises")
r('d15','function','Q','VecIssueUnit','Under srcReuse the older_pending term must be per-port: an entry is blocked only by older unissued entries with the same hxi_id.',"an entry is blocked only by older unissued entries with the same ``hxi_id``")
r('d16','function','Q','VecIssueUnit','Under srcReuse only port-0 entries must be subject to the in-order rule.',"and only port-0 entries are subject to it")
r('d17','function','Q','VecIssueUnit','A port-1 credit stall must not block port 0 and the converse.',"A port-1 credit stall therefore cannot wedge port 0, and the converse.")
r('d19','function','Q','VecIssueSlot','A slot must wait on pvl busy for port-1 ops.',"A slot waits on ``pvl`` busy.")
r('i4','function','L','VecIssueUnit','Exhausting tags or credits on port 1 must make only port-1 entries ineligible.',"Exhausting tags or credits on port 1 makes port-1 entries ineligible and nothing else.")
r('i5','function','L','VecIssueUnit','Among eligible entries the oldest must win the single grant.',"Among eligible entries the oldest wins the single grant.")
r('i6','function','L','VecCiiFlush','A flush while a tag drains must leave killed set with no re-initialization.',"A flush while a tag drains leaves ``killed`` set, with no re-initialization.")
r('j3','structure','N','BoomConfigMixins','A WithHxi2 config fragment must set numHxi = 2.',"Add ``WithHxi2`` (sets ``numHxi = 2``)")
r('a8','function','I','VecPipeline','At numHxi = 1 every new structure must be absent, not tied off.',"With ``numHxi = 1`` it is absent, not tied off.")
r('a14','structure','P','VectorParams','VectorParams must declare hxi1Zvkb, a Boolean defaulting to false, that enables the Zvkb subset on port 1.',"``hxi1Zvkb`` is a ``Boolean``, default false")
r('a15','structure','N','BoomCoreParams','BoomCoreParams must re-export the derived counts and hxi1Zvkb.',"Re-export the derived values and ``hxi1Zvkb``.")
r('a16','structure','N','hierarchy.yaml','hierarchy.yaml and the requirement lists must be regenerated first, before any node generation.',"``hierarchy.yaml`` is first so that every later generation can resolve its node.")
r('a17','interface','N','VecCiiHost','VecCiiHostIO must take a Src-Request lane count parameter.',"``VecCiiHostIO`` takes a Src-Request lane count parameter")
r('a18','function','N','BoomCore','BoomCore must change only the Rob lane count.',"``Rob`` lane count only")
r('a19','function','I','VecCiiIssue','The hxi_id == k acceptance and credit-decrement terms must be Scala-Boolean gated so port 0 text is unchanged at numHxi = 1.',"as a Scala ``Boolean`` condition, so port 0's generated text is unchanged at ``numHxi = 1``")
r('a20','function','I','VecCiiOperandServer','The lane-count check must be 4 for port 0 and 3 for port 1, with port 0 keeping the constant 4.',"becomes \"4 for port 0, 3 for port 1\"")
r('b23','function','S','VCryptoDecode','VCryptoDecode must recognize the Zvkb encodings only when hxi1Zvkb is true.',"only when ``hxi1Zvkb`` is true")
r('b24','function','S','VCryptoDecode','When usingHxi2 and hxi1Zvkb is false the Zvkb encodings must decode illegal.',"the Zvkb encodings are decoded illegal by ``VCryptoDecode`` and never execute")
r('b25','function','S','VDecode','VDecode must not recognize the Zvkb encodings when usingHxi2, whatever hxi1Zvkb is.',"whatever ``hxi1Zvkb`` is")
r('b26','interface','S','tt_cii_host_wrap_crypto','The ENABLE_ZVKB parameter of the port-1 BlackBox must be driven from hxi1Zvkb.',"it drives the ``ENABLE_ZVKB`` parameter of the port-1 BlackBox")
r('b27','function','S','VCryptoDecode','A port-1 uop must have v_is_whole_reg 0.',"and ``v_is_whole_reg`` is 0")
r('c7','function','M','VecMapTable','When v_vs2_single is set the mapper group read must read exactly one vs2 member.',"the mapper group read in ``VecMapTable`` (the non-reuse path)")
r('c8','function','M','VecIssueSlot','When v_vs2_single is set the iq_v_alu slots must pass members 1 for vs2 to VecGroupReady.',"which pass ``members = Mux(v_vs2_single, 1, v_emul)``")
r('c10','function','M','VecCiiOperandServer','The coprocessor must request vs2 at op_offset 0 only for the .vs forms.',"The coprocessor requests ``vs2`` at ``op_offset`` 0 only for the ``.vs`` forms.")
r('c12','function','M','VecMapTable','When v_vs2_single is set the reuse-path src2_emul must be forced to 1.',"on the reuse path ``src2_emul`` is forced to 1")
r('c13','function','M','VecRenameSpace','When v_vs2_single is set the bypass hit, pvs2_busy summary and per-member vs2_rdy must cover one vs2 member.',"the three readiness terms in ``VecRenameSpace``")
r('c14','function','M','VecBusyTable','When v_vs2_single is set the pvs2_busy read must cover one member.',"the ``pvs2_busy`` read in ``VecBusyTable``")
r('c15','function','M','VecRenameSpace','For hxi_id 1 src1_emul and src2_emul must resolve to v_emul and never to the funct EMUL table.',"the ``src1_emul`` and ``src2_emul`` terms resolve to ``v_emul``")
r('d7','function','Q','VecIssueSlot','An entry with hxi_id 1 must be eligible only when request && brResolved in every mode including srcReuse.',"eligibility is ``request && brResolved`` in every mode including ``srcReuse``")
r('d10','function','Q','VecIssueSlot','The +vec_no_pnr_gate plusarg must be forced off for hxi_id 1.',"``+vec_no_pnr_gate`` is forced off for ``hxi_id = 1``")
r('d11','function','Q','VCryptoDecode','VCryptoDecode must set v_is_whole_reg 0 so that the slot waits for the old-destination group.',"every port-1 op has it clear")
r('d18','function','Q','VecIssueSlot','A granted port-1 uop must have br_mask 0 and be killed only by an older exception or ROB-head flush.',"only an older exception or ROB-head flush kills it")
r('e11','function','H','VecCiiTagTable','Port 1 must be branch-non-speculative, with no branch-mask kill, cop clear or source-reuse state.',"Port 1 is branch-non-speculative")
r('e16','interface','H','tt_cii_host_wrap_crypto','The port-1 wrapper must drive Src-Request lane 3 to zero.',"the wrapper drives Src-Request lane 3 to zero")
r('e18','structure','H','VecCiiHost','The port-1 coprocessor must use three Src-Request lanes, 0-2.',"The port-1 coprocessor uses three Src-Request lanes")
r('e19','function','H','VecCiiOperandServer','The numSrcLanes check must be relaxed to the per-port value.',"is relaxed to this per-port value")
r('h9','function','K','VCryptoDecode','Encodings that decode rejects must never reach the host issue path.',"never reach the host issue path")
r('j1','function','N','VecPipeline','Children must regenerate before their parents.',"Children regenerate before their parents.")
nr=norm(rst); bad=0
key=lambda t:(t[0][0],int(t[0][1:]))
Rq=list({t[0]:t for t in Rq}.values())
Rq.sort(key=key)
out=["family: hxi2","description: >","  Dual-HXI: the second coprocessor port (crypto) on the shared IQ_V_ALU - numHxi, steering and decode,","  per-port host, VRF ports, completion, and the numHxi=1 identity.","spec_sources:","  - docs_caracal/src/hxi2.rst","","groups:"]
for k,v in G.items(): out.append("  %s: %s"%(k,v))
out+=["","reqs:",""]
for i,k,s,o,st,q in Rq:
    if norm(q) not in nr: print("MISSING",i,q); bad+=1
    a,h=H[s]
    out+=["  - id: spec-hxi2.%s"%i,"    kind: %s"%k,"    statement: >","      %s"%st,"    source:","      file: docs_caracal/src/hxi2.rst","      anchor: %s"%a,"      heading: \"%s\""%h,"      quote: >","        %s"%q,"    notes: >","      Owner node: %s."%o,""]
cov={}
for i,k,s,o,st,q in Rq: cov.setdefault(s,[]).append("spec-hxi2."+i)
out+=["coverage:","","  - file: docs_caracal/src/hxi2.rst","    heading: \"Dual-HXI: a Second Coprocessor Port\"","    skipped: non-normative introduction and terminology","","  - file: docs_caracal/src/hxi2.rst","    anchor: hxi2-scope","    heading: \"Scope and fixed decisions\"","    skipped: restates the owner decisions; each is a requirement in the section that realizes it",""]
for s in "PISEMQTHVCKOLN":
    a,h=H[s]
    if s=="Q":
        out+=["  - file: docs_caracal/src/hxi2.rst","    anchor: hxi2-iq","    heading: \"Head-of-line blocking and ordering\"","    skipped: covered by the Port steering requirements (d14-d19)",""]
    if s not in cov:
        out+=["  - file: docs_caracal/src/hxi2.rst","    anchor: %s"%a,"    heading: \"%s\""%h,"    skipped: records the rejected dedicated-queue alternative; non-normative",""]; continue
    out+=["  - file: docs_caracal/src/hxi2.rst","    anchor: %s"%a,"    heading: \"%s\""%h,"    reqs: [%s]"%", ".join(cov[s]),""]
out+=["  - file: docs_caracal/src/hxi2.rst","    anchor: hxi2-blast","    heading: \"Ungated blast radius\"","    skipped: list of nodes to regenerate; derived from the requirements above","","  - file: docs_caracal/src/hxi2.rst","    anchor: hxi2-escal","    heading: \"Escalations\"","    skipped: open owner questions, not obligations",""]
txt="\n".join(out)
open(R+"docs_caracal/hxi2-reqs/spec-hxi2.yaml","w").write(txt)
open(R+"src/main/nlhdl/reqs/spec-hxi2.yaml","w").write(txt)
print(len(Rq),"reqs, bad",bad)
