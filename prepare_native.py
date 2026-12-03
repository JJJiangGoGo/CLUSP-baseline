"""Prepare an isolated native application build against frozen ns-3 core DLLs."""
from pathlib import Path
import hashlib
import json
import re
import shutil
import zipfile

ROOT=Path(__file__).resolve().parent
PILOT=Path('E:/Learning/CLUSP_Paper_20261029')
OLD=Path('E:/ForC/CLUSP_Learning/full/ns-3.37')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def main():
    source=ROOT/'source'
    if source.exists():raise RuntimeError('Source already prepared; refusing overwrite')
    with zipfile.ZipFile(PILOT/'frozen/committed_source.zip') as z:z.extractall(source)
    deps=ROOT/'dependencies';deps.mkdir()
    # Copy ordinary source headers, excluding all binary and user application state.
    for p in sorted((OLD/'src').rglob('*.h')):
        dest=deps/'ns3/src'/p.relative_to(OLD/'src');dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
    include=deps/'include'
    snapshot_ns3=source/'full/ns-3.37'
    for p in sorted((OLD/'build/include').rglob('*.h')):
        dest=include/p.relative_to(OLD/'build/include');dest.parent.mkdir(parents=True,exist_ok=True)
        text=p.read_text(encoding='utf-8')
        text=text.replace(OLD.as_posix()+'/contrib/',snapshot_ns3.as_posix()+'/contrib/')
        text=text.replace(OLD.as_posix()+'/src/',(deps/'ns3/src').as_posix()+'/')
        text=text.replace(OLD.as_posix()+'/build/include/',include.as_posix()+'/')
        dest.write_text(text,encoding='utf-8')
    imports=deps/'imports';imports.mkdir()
    for p in sorted((OLD/'build/lib').glob('*.dll.a')):
        if 'UTCProject' not in p.name:shutil.copy2(p,imports/p.name)
    cmake=(snapshot_ns3/'contrib/UTCProject/CMakeLists.txt').read_text(encoding='utf-8')
    files=re.search(r'\bSOURCE_FILES\s+(.*?)\bHEADER_FILES',cmake,re.S)[1].split()
    project=snapshot_ns3/'contrib/UTCProject'
    lines=['cmake_minimum_required(VERSION 3.20)','project(CLUSP_Paper_Native LANGUAGES CXX)',
        'set(CMAKE_CXX_STANDARD 17)','set(CMAKE_CXX_EXTENSIONS ON)',
        'set(CMAKE_EXPORT_COMPILE_COMMANDS ON)','set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)',
        'set(CMAKE_CXX_FLAGS_RELEASE "-O2 -g -DNDEBUG")',
        'set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")',
        'set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")',
        'set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")',
        'add_compile_definitions(HAVE_SQLITE3 HAVE_STDINT_H NS3_ASSERT_ENABLE NS3_BUILD_PROFILE_DEBUG NS3_LOG_ENABLE)',
        f'add_compile_definitions(PROJECT_SOURCE_PATH="{snapshot_ns3.as_posix()}")',
        f'include_directories("{include.as_posix()}" "C:/CLUSP/runtime/msys64/mingw64/include")']
    libs=[]
    for p in sorted(imports.glob('*.dll.a')):
        target='native_'+re.sub(r'\W','_',p.stem)
        lines += [f'add_library({target} SHARED IMPORTED)',f'set_target_properties({target} PROPERTIES IMPORTED_IMPLIB "{p.as_posix()}" IMPORTED_LOCATION "{(PILOT/"frozen/lib"/p.name[:-2]).as_posix()}")']
        libs.append(target)
    lines += ['add_library(UTCProject SHARED']+[f'  "{(project/f).as_posix()}"' for f in files]+[')',
        'set_target_properties(UTCProject PROPERTIES OUTPUT_NAME "ns3.37-UTCProject-default" PREFIX "lib")',
        'target_compile_options(UTCProject PRIVATE -Wall -fno-semantic-interposition)',
        'target_link_libraries(UTCProject PRIVATE '+' '.join(libs)+' "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a" "C:/CLUSP/runtime/msys64/mingw64/lib/libsqlite3.dll.a" wsock32 ws2_32)',
        f'add_executable(utc-sim "{(snapshot_ns3/"scratch/utc-sim.cc").as_posix()}")',
        'target_compile_options(utc-sim PRIVATE -Wall -fno-semantic-interposition)',
        'target_link_libraries(utc-sim PRIVATE UTCProject '+' '.join(libs)+' "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a" wsock32 ws2_32)',
        f'add_executable(reliability-domain-test "{(project/"test/reliable-business-test.cc").as_posix()}")',
        'target_compile_options(reliability-domain-test PRIVATE -Wall -Wextra -Werror)',
        'target_link_libraries(reliability-domain-test PRIVATE UTCProject "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a")']
    (ROOT/'CMakeLists.txt').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    entries=[{'path':p.relative_to(deps).as_posix(),'sha256':sha(p),'bytes':p.stat().st_size} for p in sorted(deps.rglob('*')) if p.is_file()]
    (ROOT/'dependency_manifest.json').write_text(json.dumps(entries,indent=2),encoding='utf-8')
    (ROOT/'.gitignore').write_text('dependencies/\nbuild/\ndiagnostics/\nnative_runs/\n__pycache__/\n*.log\n*.zip\nsource/**/__pycache__/\n',encoding='utf-8')
    print(json.dumps({'source':str(source),'upstream_header_and_import_files':len(entries),'application_sources':len(files),'native_core':'frozen ns-3 core DLLs reused; application compiled from archived source'},indent=2))

if __name__=='__main__':main()
