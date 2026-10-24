"""Original model/reference whitelist and shared independent arithmetic paths."""
import json
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_current_cohort_offline'))
from common import SOURCE,SOURCE_SHA,RAW,RAW_SHA,module,need,same,dump,finite_tree,hashed
cpj=module('row_chord_cpj',HERE/'contact_prediction_journal_offline/independent_journal.py')
cohort=module('row_chord_old_reader',HERE/'contact_current_cohort_offline/reader.py')


def prepared(root):
    data,queries,reference=cohort.bind(root,root/'build/contact_current_cohort_20261024/inputs')
    need(len(data[2]['models'])==94,'complete94');return dict(origin=reference['origin'],a=.155,b=.160,models=data[2]['models'],reference_axes=reference['reference'])
