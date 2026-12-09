import { useEffect, useRef, useState } from 'react'
import { parseObjectTrajectoryFile } from '../api/client'
import type { ObjectTrajectoryData } from '../state/Trajectory'
import { matchClientMeshFile } from '../three/SceneObject'
import { ServerFileModal } from './ServerFileModal'

export interface ClientObjectLoadRequest {
  trajectoryName: string
  trajectory: ObjectTrajectoryData
  meshFiles: File[]
  embedded: boolean
}

export interface ServerObjectLoadRequest {
  trajectoryPath?: string
  trajectoryName?: string
  embeddedTrajectory?: ObjectTrajectoryData
  meshDir?: string
  meshPaths?: Record<string, string>
}

interface LoadObjectModalProps {
  fileExplorerSide: 'client' | 'server'
  embeddedSource?: {
    trajectoryName: string
    data: ObjectTrajectoryData
  } | null
  initialMeshDir?: string
  onLoadClient: (req: ClientObjectLoadRequest) => Promise<void>
  onLoadServer: (req: ServerObjectLoadRequest) => Promise<void>
  onCancel: () => void
}

type ServerBrowseTarget =
  | { kind: 'trajectory' }
  | { kind: 'mesh-dir' }
  | { kind: 'mesh-file'; objectName: string }

export function LoadObjectModal({
  fileExplorerSide,
  embeddedSource = null,
  initialMeshDir = '',
  onLoadClient,
  onLoadServer,
  onCancel,
}: LoadObjectModalProps) {
  const isEmbedded = embeddedSource !== null
  const [clientTrajName, setClientTrajName] = useState(embeddedSource?.trajectoryName ?? '')
  const [clientTrajData, setClientTrajData] = useState<ObjectTrajectoryData | null>(embeddedSource?.data ?? null)
  const [clientMeshFiles, setClientMeshFiles] = useState<File[]>([])
  const [parsingTraj, setParsingTraj] = useState(false)

  const [serverTrajPath, setServerTrajPath] = useState('')
  const [serverMeshDir, setServerMeshDir] = useState(initialMeshDir)
  const [serverMeshOverrides, setServerMeshOverrides] = useState<Record<string, string>>({})
  const [serverBrowse, setServerBrowse] = useState<ServerBrowseTarget | null>(null)

  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')

  const trajInputRef = useRef<HTMLInputElement>(null)
  const meshFolderInputRef = useRef<HTMLInputElement>(null)
  const meshFilesInputRef = useRef<HTMLInputElement>(null)

  useEffect(() => {
    const folderInput = meshFolderInputRef.current
    if (!folderInput) return
    folderInput.setAttribute('webkitdirectory', '')
    folderInput.setAttribute('directory', '')
  }, [])

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape' && !serverBrowse && !loading) {
        e.stopPropagation()
        onCancel()
      }
    }
    window.addEventListener('keydown', onKeyDown, true)
    return () => window.removeEventListener('keydown', onKeyDown, true)
  }, [onCancel, serverBrowse, loading])

  const handleClientTrajChange = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0]
    e.target.value = ''
    if (!file) return
    setError('')
    setParsingTraj(true)
    try {
      const parsed = await parseObjectTrajectoryFile(file)
      setClientTrajName(file.name)
      setClientTrajData(parsed)
    } catch (err) {
      setClientTrajName('')
      setClientTrajData(null)
      setError(err instanceof Error ? err.message : String(err))
    } finally {
      setParsingTraj(false)
    }
  }

  const handleClientMeshSelection = (e: React.ChangeEvent<HTMLInputElement>) => {
    const selected = Array.from(e.target.files ?? [])
    e.target.value = ''
    if (selected.length === 0) return
    setError('')
    setClientMeshFiles(prev => {
      // Merge newly selected mesh files so users can pick multiple explicit files or a folder.
      const byKey = new Map<string, File>()
      for (const f of prev) byKey.set(f.webkitRelativePath || f.name, f)
      for (const f of selected) byKey.set(f.webkitRelativePath || f.name, f)
      return Array.from(byKey.values())
    })
  }

  const handleServerBrowseConfirm = (paths: string[]) => {
    const target = serverBrowse
    setServerBrowse(null)
    if (!target || paths.length === 0) return
    setError('')
    if (target.kind === 'trajectory') {
      setServerTrajPath(paths[0])
    } else if (target.kind === 'mesh-dir') {
      setServerMeshDir(paths[0])
    } else if (target.kind === 'mesh-file') {
      setServerMeshOverrides(prev => ({ ...prev, [target.objectName]: paths[0] }))
    }
  }

  const activeObjectNames = isEmbedded
    ? embeddedSource.data.object_names
    : clientTrajData?.object_names ?? []
  const activeFrameCount = isEmbedded
    ? embeddedSource.data.object_pos_w.length
    : clientTrajData?.object_pos_w.length ?? 0

  const clientMatches = activeObjectNames.map(name => ({
    name,
    file: matchClientMeshFile(name, clientMeshFiles),
  }))
  const clientAllMatched = activeObjectNames.length > 0 && clientMatches.every(m => m.file !== null)

  const serverHasAllOverrides = isEmbedded && embeddedSource.data.object_names.every(
    name => Boolean(serverMeshOverrides[name]?.trim()),
  )
  const canLoadClient = !loading && !parsingTraj && clientTrajData !== null && clientAllMatched
  // In server standalone mode, meshDir is optional: omitting it resolves symlinks/meshes from the .npz's own directory.
  const canLoadServer = !loading && (
    isEmbedded
      ? Boolean(serverMeshDir.trim() || serverHasAllOverrides)
      : Boolean(serverTrajPath.trim())
  )
  const canLoad = fileExplorerSide === 'client' ? canLoadClient : canLoadServer

  const handleLoad = async () => {
    if (!canLoad) return
    setLoading(true)
    setError('')
    try {
      if (fileExplorerSide === 'client') {
        if (!clientTrajData) return
        await onLoadClient({
          trajectoryName: clientTrajName || 'object_trajectory.npz',
          trajectory: clientTrajData,
          meshFiles: clientMeshFiles,
          embedded: isEmbedded,
        })
      } else {
        const cleanedOverrides: Record<string, string> = {}
        for (const [k, v] of Object.entries(serverMeshOverrides)) {
          if (v.trim()) cleanedOverrides[k] = v.trim()
        }
        await onLoadServer({
          trajectoryPath: isEmbedded ? undefined : serverTrajPath.trim(),
          trajectoryName: isEmbedded ? embeddedSource.trajectoryName : undefined,
          embeddedTrajectory: isEmbedded ? embeddedSource.data : undefined,
          meshDir: serverMeshDir.trim() || undefined,
          meshPaths: Object.keys(cleanedOverrides).length > 0 ? cleanedOverrides : undefined,
        })
      }
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err))
      setLoading(false)
    }
  }

  return (
    <div style={backdropStyle} onClick={() => { if (!loading) onCancel() }}>
      <div style={modalStyle} onClick={e => e.stopPropagation()}>
        <div style={headerStyle}>
          <span style={{ fontWeight: 'bold', fontSize: '13px', color: '#eef' }}>
            {isEmbedded ? 'Load Embedded Object Meshes' : 'Load Object Trajectory'} ({fileExplorerSide === 'server' ? 'Server' : 'Client'})
          </span>
          <button onClick={onCancel} disabled={loading} style={smallBtnStyle}>✕</button>
        </div>

        {/* Trajectory source section */}
        <div style={sectionStyle}>
          <div style={sectionTitleStyle}>1. Object Trajectory (.npz)</div>
          {isEmbedded ? (
            <div style={{ fontSize: '12px', color: '#cde' }}>
              Embedded in <strong>{embeddedSource.trajectoryName}</strong> ({activeFrameCount} frames, {activeObjectNames.length} object{activeObjectNames.length === 1 ? '' : 's'})
            </div>
          ) : fileExplorerSide === 'server' ? (
            <div style={rowStyle}>
              <input
                type="text"
                value={serverTrajPath}
                onChange={e => setServerTrajPath(e.target.value)}
                placeholder="/path/to/object_trajectory.npz (or *_retargeted.npz)"
                style={pathInputStyle}
                disabled={loading}
              />
              <button
                type="button"
                onClick={() => setServerBrowse({ kind: 'trajectory' })}
                disabled={loading}
                style={smallBtnStyle}
              >
                Browse...
              </button>
            </div>
          ) : (
            <div style={rowStyle}>
              <div
                style={{ ...clientPathDisplayStyle, color: clientTrajName ? '#eef' : '#778' }}
                title={clientTrajName || 'No .npz trajectory selected'}
              >
                {parsingTraj
                  ? 'Parsing .npz...'
                  : clientTrajName
                    ? `${clientTrajName} (${activeFrameCount} frames, ${activeObjectNames.length} object${activeObjectNames.length === 1 ? '' : 's'})`
                    : 'No .npz trajectory selected'}
              </div>
              <button
                type="button"
                onClick={() => trajInputRef.current?.click()}
                disabled={loading || parsingTraj}
                style={smallBtnStyle}
              >
                Browse .npz...
              </button>
            </div>
          )}
        </div>

        {/* Mesh folder / files section */}
        <div style={sectionStyle}>
          <div style={sectionTitleStyle}>
            2. Object Meshes (.obj / .stl / .glb — 1:1 pre-scaled)
          </div>
          {fileExplorerSide === 'server' ? (
            <div style={rowStyle}>
              <input
                type="text"
                value={serverMeshDir}
                onChange={e => setServerMeshDir(e.target.value)}
                placeholder={
                  isEmbedded
                    ? '/path/to/clip_dir or shared object_meshes/'
                    : 'Optional: defaults to .npz directory (follows symlinks)'
                }
                style={pathInputStyle}
                disabled={loading}
              />
              <button
                type="button"
                onClick={() => setServerBrowse({ kind: 'mesh-dir' })}
                disabled={loading}
                style={smallBtnStyle}
              >
                Browse Folder...
              </button>
            </div>
          ) : (
            <div style={{ display: 'flex', alignItems: 'center', gap: '6px', flexWrap: 'wrap' }}>
              <button
                type="button"
                onClick={() => meshFolderInputRef.current?.click()}
                disabled={loading}
                style={smallBtnStyle}
              >
                Select Mesh Folder...
              </button>
              <button
                type="button"
                onClick={() => meshFilesInputRef.current?.click()}
                disabled={loading}
                style={smallBtnStyle}
              >
                Select Mesh File(s)...
              </button>
              {clientMeshFiles.length > 0 && (
                <>
                  <span style={{ fontSize: '11px', color: '#9cd' }}>
                    {clientMeshFiles.length} file{clientMeshFiles.length === 1 ? '' : 's'} available
                  </span>
                  <button
                    type="button"
                    onClick={() => setClientMeshFiles([])}
                    disabled={loading}
                    style={{ ...smallBtnStyle, fontSize: '11px', padding: '2px 6px' }}
                  >
                    Clear
                  </button>
                </>
              )}
            </div>
          )}
        </div>

        {/* Detected objects list & resolution status */}
        {activeObjectNames.length > 0 && (
          <div style={sectionStyle}>
            <div style={sectionTitleStyle}>
              Objects ({activeObjectNames.length}) — loaded at 1:1 meter scale
            </div>
            <div style={objectListStyle}>
              {activeObjectNames.map((name, idx) => {
                const matchedClient = fileExplorerSide === 'client' ? clientMatches[idx]?.file : null
                return (
                  <div key={`${name}-${idx}`} style={objectRowStyle}>
                    <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', gap: '8px' }}>
                      <span style={{ color: '#eef', fontSize: '12px', fontWeight: 'bold' }}>{name}</span>
                      <span style={{ color: '#9cd', fontSize: '11px' }}>1:1</span>
                    </div>
                    {fileExplorerSide === 'client' ? (
                      <div style={{ fontSize: '11px', color: matchedClient ? '#7d9' : '#f88' }}>
                        {matchedClient
                          ? `✓ Matched: ${matchedClient.webkitRelativePath || matchedClient.name}`
                          : `✗ Missing: ${name}.obj / .stl / .glb`}
                      </div>
                    ) : (
                      <div style={rowStyle}>
                        <input
                          type="text"
                          value={serverMeshOverrides[name] ?? ''}
                          onChange={e => setServerMeshOverrides(prev => ({ ...prev, [name]: e.target.value }))}
                          placeholder={`Optional explicit mesh override for '${name}'`}
                          style={{ ...pathInputStyle, fontSize: '11px' }}
                          disabled={loading}
                        />
                        <button
                          type="button"
                          onClick={() => setServerBrowse({ kind: 'mesh-file', objectName: name })}
                          disabled={loading}
                          style={{ ...smallBtnStyle, fontSize: '11px' }}
                        >
                          File...
                        </button>
                      </div>
                    )}
                  </div>
                )
              })}
            </div>
          </div>
        )}

        <div style={{ fontSize: '11px', color: '#889' }}>
          Meshes are loaded at 1:1 scale; trajectory positions and orientations are never scaled or modified. Existing loaded objects will be kept.
        </div>

        {error && (
          <div style={{ color: '#f66', fontSize: '11px', whiteSpace: 'pre-wrap' }}>{error}</div>
        )}

        <div style={footerStyle}>
          <button type="button" onClick={onCancel} disabled={loading} style={smallBtnStyle}>Cancel</button>
          <button type="button" onClick={handleLoad} disabled={!canLoad} style={confirmBtnStyle}>
            {loading ? 'Loading...' : activeObjectNames.length > 1 ? `Load (${activeObjectNames.length})` : 'Load'}
          </button>
        </div>

        <input
          ref={trajInputRef}
          type="file"
          accept=".npz"
          style={{ display: 'none' }}
          onChange={handleClientTrajChange}
        />
        <input
          ref={meshFolderInputRef}
          type="file"
          style={{ display: 'none' }}
          onChange={handleClientMeshSelection}
        />
        <input
          ref={meshFilesInputRef}
          type="file"
          accept=".obj,.stl,.glb"
          multiple
          style={{ display: 'none' }}
          onChange={handleClientMeshSelection}
        />
      </div>

      {serverBrowse && (
        <ServerFileModal
          title={
            serverBrowse.kind === 'trajectory'
              ? 'Select Object Trajectory (.npz)'
              : serverBrowse.kind === 'mesh-dir'
                ? 'Select Shared Object Mesh Folder'
                : `Select Mesh for '${serverBrowse.objectName}'`
          }
          mode={serverBrowse.kind === 'mesh-dir' ? 'open-dir' : 'open-file'}
          extensions={
            serverBrowse.kind === 'trajectory'
              ? ['.npz']
              : serverBrowse.kind === 'mesh-file'
                ? ['.obj', '.stl', '.glb']
                : undefined
          }
          onConfirm={handleServerBrowseConfirm}
          onCancel={() => setServerBrowse(null)}
        />
      )}
    </div>
  )
}

const backdropStyle: React.CSSProperties = {
  position: 'fixed',
  inset: 0,
  background: 'rgba(0, 0, 0, 0.65)',
  display: 'flex',
  alignItems: 'center',
  justifyContent: 'center',
  zIndex: 1100,
}

const modalStyle: React.CSSProperties = {
  width: 'min(760px, 94vw)',
  maxHeight: '85vh',
  background: '#1e1e36',
  border: '1px solid #446',
  borderRadius: '6px',
  padding: '12px',
  display: 'flex',
  flexDirection: 'column',
  gap: '10px',
  color: '#dde',
  fontFamily: 'monospace',
}

const headerStyle: React.CSSProperties = {
  display: 'flex',
  alignItems: 'center',
  justifyContent: 'space-between',
}

const sectionStyle: React.CSSProperties = {
  display: 'flex',
  flexDirection: 'column',
  gap: '6px',
  padding: '8px',
  background: '#141426',
  border: '1px solid #335',
  borderRadius: '4px',
}

const sectionTitleStyle: React.CSSProperties = {
  fontSize: '11px',
  fontWeight: 'bold',
  color: '#9cd',
}

const rowStyle: React.CSSProperties = {
  display: 'flex',
  alignItems: 'center',
  gap: '6px',
}

const objectListStyle: React.CSSProperties = {
  display: 'flex',
  flexDirection: 'column',
  gap: '6px',
  maxHeight: '28vh',
  overflowY: 'auto',
}

const objectRowStyle: React.CSSProperties = {
  display: 'flex',
  flexDirection: 'column',
  gap: '4px',
  padding: '6px',
  background: '#1e1e36',
  border: '1px solid #335',
  borderRadius: '3px',
}

const pathInputStyle: React.CSSProperties = {
  flex: 1,
  minWidth: 0,
  padding: '4px 6px',
  background: '#1e1e36',
  color: '#eef',
  border: '1px solid #446',
  borderRadius: '3px',
  fontSize: '12px',
  fontFamily: 'monospace',
}

const clientPathDisplayStyle: React.CSSProperties = {
  flex: 1,
  minWidth: 0,
  padding: '4px 6px',
  background: '#1e1e36',
  border: '1px solid #335',
  borderRadius: '3px',
  fontSize: '12px',
  overflow: 'hidden',
  textOverflow: 'ellipsis',
  whiteSpace: 'nowrap',
}

const footerStyle: React.CSSProperties = {
  display: 'flex',
  justifyContent: 'flex-end',
  gap: '6px',
  marginTop: '2px',
}

const smallBtnStyle: React.CSSProperties = {
  padding: '4px 8px',
  background: '#2c2c50',
  color: '#dde',
  border: '1px solid #446',
  borderRadius: '3px',
  cursor: 'pointer',
  fontSize: '12px',
  fontFamily: 'monospace',
  flexShrink: 0,
}

const confirmBtnStyle: React.CSSProperties = {
  ...smallBtnStyle,
  background: '#355480',
  borderColor: '#5882b8',
  color: '#fff',
}
