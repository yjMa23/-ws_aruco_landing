"""All original six current model classes and same comparison reference; no old optimum."""
import sys
from fractions import Fraction as F
from pathlib import Path
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_continuous_row_chord_offline'))
from row_chord_data import cohort,module,need,same,dump,finite_tree,cpj
row=module('physical_endpoint_reader',HERE/'contact_continuous_row_chord_offline/verify_row_chord.py')


def prepared(root):
    axes,queries,reference=cohort.bind(root,root/'build/contact_current_cohort_20261024/inputs')
    for axis in range(6):
        retained={r['id']:r for r in reference['reference'][axis]['retained']}
        for model in axes[axis]['models']:
            spec=model['spec'];physical=retained[model['key'][3]];need(physical['cap']==spec['amplitude'] and same(physical['interval'],model['interval']),'original physical amplitude/domain')
            if spec['harmonic']:
                w=model['interval'];need(w[0]<=w[1] and max(abs(F(x)-F(spec['frequency']))for x in w)<=F(spec['radius']),'original linearization covers physical domain')
    return dict(origin=reference['origin'],a=.155,b=.160,axes=axes,reference_axes=reference['reference'])
