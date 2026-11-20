"""Compile/call only the actual C++ storage authorization helper, never Source.step."""
import json
import copy
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import test_recovery_storage_routing as fixture
HERE, GIB = fixture.HERE, fixture.GIB


class SourceStorageRoutingTest(unittest.TestCase):
    setUp = fixture.RecoveryRoutingTest.setUp
    command = fixture.RecoveryRoutingTest.command
    @classmethod
    def setUpClass(cls):
        source=(fixture.IMPLEMENTATION/'sensor_source.cpp').read_text()
        block=source[source.index('constexpr std::uintmax_t GiB='):source.index('\nvoid durable(')]
        block='\n'.join(line for line in block.splitlines() if not line.startswith(('Json vector(', 'double elapsed(')))
        call=('auto cap=authorize_storage_case(root,evidence,directory);std::cout<<cap;' if
              'std::uintmax_t authorize_storage_case' in block else
              'authorize_storage_case(root,evidence,directory);std::cout<<96*GiB;')
        code='''#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <array>
#include <cstdlib>
#include <openssl/evp.h>
using Json=nlohmann::json;
namespace fs=std::filesystem;
namespace j {constexpr std::uintmax_t kMaxPayload=16*1024*1024;}
'''+block+'''\nint main(int argc,char**argv){try {if(argc!=4)return 3;fs::path root=argv[1],evidence=argv[2],directory=argv[3];'''+call+'''return 0;}catch(const std::exception&e){std::cerr<<e.what();return 2;}}\n'''
        if fixture.STAGED:
            folder=Path(tempfile.mkdtemp(prefix='cpp_auth_',dir=HERE/'checks'))
        else:
            work=tempfile.TemporaryDirectory(prefix='cpp_auth_');cls.addClassCleanup(work.cleanup)
            folder=Path(work.name)
        src=folder/'source_storage_helper.cpp';cls.exe=folder/'source_storage_helper'
        # Keep every compiled test helper in its own directory for evidence history.
        src.write_text(code)
        p=subprocess.run(['/usr/bin/c++','-std=c++17','-O2',str(src),'-lcrypto','-o',str(cls.exe)],text=True,capture_output=True)
        if p.returncode:raise RuntimeError(p.stderr)

    def cpp(self,case,command,accepted=True):
        env=dict(os.environ);env.update(command['environment'])
        p=subprocess.run([str(self.exe),str(self.root),str(self.ext),str(case/'source/frame_0')],env=env,text=True,capture_output=True)
        if accepted:
            self.assertEqual(p.returncode,0,p.stderr)
            self.assertEqual(int(p.stdout),112*GIB)
        else:self.assertNotEqual(p.returncode,0,p.stdout)

    def test_cpp_new_diagnostic_and_strict_roots_and_cap(self):
        for mode in ['diagnostic','strict']:
            case,cmd,_=self.command(mode);self.cpp(case,cmd)

    def test_cpp_source_only_is_not_a_diagnostic_mission(self):
        p=dict(self.auth,status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        case,cmd,_=self.command('SOURCE_ONLY',p);self.cpp(case,cmd)
        cmd['full_functional_attempt']=True;(case/'command.json').write_text(json.dumps(cmd));self.cpp(case,cmd,False)

    def test_cpp_hash_mode_and_cap_tampering_rejected(self):
        case,cmd,p=self.command()
        original=p.read_text();bad=json.loads(original);bad['persistent_cap_bytes']=113*GIB;p.write_text(json.dumps(bad));self.cpp(case,cmd,False)
        import hashlib
        cmd['authorization_preflight']['sha256']=hashlib.sha256(p.read_bytes()).hexdigest();(case/'command.json').write_text(json.dumps(cmd));self.cpp(case,cmd,False)
        p.write_text(original);cmd['authorization_preflight']['sha256']=hashlib.sha256(p.read_bytes()).hexdigest();cmd['mode']='strict';cmd['environment']['CONTACT_OBSERVED_STATIC_MODE']='strict';(case/'command.json').write_text(json.dumps(cmd));self.cpp(case,cmd,False)

    def test_cpp_rehashed_unauthorized_values_still_fail_closed(self):
        case,cmd,p=self.command()
        mutations=[]
        for key,value in [('scope','OLD_SCOPE'),('authorization_initial_attempts_used',8),
                          ('original_seven_ledger_sha256','b'*64),('prior_ledger_sha256','invalid'),
                          ('source_prefix_sequence',359),('full_functional_attempts_limit',8),
                          ('full_functional_attempts_used',7),('persistent_cap_bytes',True),
                          ('scratch_cap_bytes',3*GIB),('free_floor_bytes',GIB),('storage_purpose','SOURCE_ONLY')]:
            v=copy.deepcopy(self.auth);v[key]=value;mutations.append(v)
        for mode in ['diagnostic','strict','SOURCE_ONLY']:
            v=copy.deepcopy(self.auth);v['storage_routing']['output_roots'][mode]=str(self.base);mutations.append(v)
        v=copy.deepcopy(self.auth);v['storage_routing']['output_roots']['other']=str(self.ext);mutations.append(v)
        v=copy.deepcopy(self.auth);v.pop('storage_routing');mutations.append(v)
        for v in mutations:
            p.write_text(json.dumps(v));cmd['authorization_preflight']['sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
            cmd['authorization_preflight']['scope']=v['scope'];(case/'command.json').write_text(json.dumps(cmd))
            with self.subTest(value=v):self.cpp(case,cmd,False)

    def test_cpp_old_eighth_routes_keep_96_cap(self):
        old=dict(self.auth);old.pop('storage_routing');old.update(persistent_cap_bytes=96*GIB,full_functional_attempts_limit=8,full_functional_attempts_used=7,source_prefix_sequence=359)
        for mode in ['diagnostic','strict']:
            case,cmd,_=self.command(mode,old);env=dict(os.environ);env.update(cmd['environment'])
            p=subprocess.run([str(self.exe),str(self.root),str(self.ext),str(case/'source/frame_0')],env=env,text=True,capture_output=True)
            self.assertEqual(p.returncode,0,p.stderr);self.assertEqual(int(p.stdout),96*GIB)


if __name__=='__main__':unittest.main(verbosity=2)
