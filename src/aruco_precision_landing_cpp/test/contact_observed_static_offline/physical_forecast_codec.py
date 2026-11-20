"""Lossless physical_bin storage only; no numerical or qualification decisions."""
QUERY_FIELDS=('derivative','diagnostic','linear_upper','query_pad','rows','sign','tau','upper','weights')
DIAGNOSTIC_FIELDS=frozenset(('backend_attempted','cached','native','pivots','purification','reported_upper','stop','total_s','used_fallback'))
RAW_FIELDS=frozenset(('axis','bin_count','index','key','model_id','observed','original_rows','queries','record','revision','rows','samples','schema'))
ENVELOPE_FIELDS=frozenset(('tick','episode','frame_id','axis_generation'))
ENCODED_FIELDS=frozenset(('encoding','query_fields','diagnostic_fields'))


def _need(condition,reason):
    if not condition:raise ValueError(reason)


def unpack_physical_record(record:dict)->dict:
    """Restore all raw query/diagnostic nodes; malformed v1 storage raises ValueError.

    Unencoded records retain their original object and semantics. This function
    does no IO, floating arithmetic, type coercion, or mathematical verification.
    Strict journal parsing must reject lexical duplicate keys before this API.
    """
    _need(type(record) is dict,'PHYSICAL_CODEC_RECORD_OBJECT')
    if record.get('record')!='physical_bin' or 'encoding' not in record:return record
    _need(record['encoding']=='physical_bin_columns_v1' and record.get('schema')=='physical_forecast_v1',
          'PHYSICAL_CODEC_UNKNOWN_VERSION_OR_SCHEMA')
    keys=set(record)
    _need(RAW_FIELDS|ENCODED_FIELDS<=keys and keys<=RAW_FIELDS|ENVELOPE_FIELDS|ENCODED_FIELDS,'PHYSICAL_CODEC_TOP_KEYS')
    _need(type(record['query_fields']) is list and record['query_fields']==list(QUERY_FIELDS),'PHYSICAL_CODEC_QUERY_FIELDS')
    names=record['diagnostic_fields']
    _need(type(names) is list and all(type(n) is str and n in DIAGNOSTIC_FIELDS for n in names) and
          names==sorted(set(names)),'PHYSICAL_CODEC_DIAGNOSTIC_FIELDS')
    _need(type(record['queries']) is list,'PHYSICAL_CODEC_QUERIES_ARRAY')
    queries=[];used=0
    for row in record['queries']:
        _need(type(row) is list and len(row)==len(QUERY_FIELDS),'PHYSICAL_CODEC_QUERY_ROW')
        diagnostic=row[1]
        _need(type(diagnostic) is list and len(diagnostic)==2,'PHYSICAL_CODEC_DIAGNOSTIC_ROW')
        mask,values=diagnostic
        _need(type(mask) is int and 0<=mask<(1<<len(names)) and type(values) is list and
              len(values)==mask.bit_count(),'PHYSICAL_CODEC_MASK_OR_VALUES')
        restored={};index=0
        for bit,name in enumerate(names):
            if mask&(1<<bit):restored[name]=values[index];index+=1
        used|=mask;query=dict(zip(QUERY_FIELDS,row));query['diagnostic']=restored;queries.append(query)
    _need(used==(1<<len(names))-1,'PHYSICAL_CODEC_UNUSED_DIAGNOSTIC_FIELD')
    result={key:value for key,value in record.items() if key not in ENCODED_FIELDS}
    result['queries']=queries
    return result
