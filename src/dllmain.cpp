// BasementFloors: floor -1 for buildings with cellars, in the standard floor switcher.
//
// The game keeps PlayerInterface::currentFloor in 0..3 and ~40 places read it (placement,
// collision tests...), so -1 is never written there permanently. Instead this plugin keeps
// its own "basement view" flag:
//   * setCurrentFloor(-1) near a cellar building -> basement view on, game floor stays 0
//     (the game then hides floors 1..3 as usual);
//   * every frame, in cellar buildings near the camera, all floor-0 parts whose FCS record
//     name does not start with "[cellar]" are hidden; leaving the view shows them again;
//   * MainBarGUI::update sees currentFloor = -1 for the duration of the call, so the
//     standard label reads "Floor -1".
// Game layout values are the ones of Kenshi 1.0.65 (VC++ 2010 build); this DLL is built
// with v142, so members behind std::string are read at raw offsets, never via headers.

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#define BOOST_USE_WINDOWS_H
#include <windows.h>
#ifndef _INCLUDED_AMM
#define _INCLUDED_AMM
#endif
struct rmp_seg;

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <unordered_set>
#include <cstring>
#include <string>
#include <vector>
#include <sstream>

#include <Debug.h>
#include <core/Functions.h>
#include <kenshi/Kenshi.h>
#include <kenshi/Globals.h>
#include <kenshi/GameWorld.h>
#include <kenshi/PlayerInterface.h>
#include <kenshi/Building/Building.h>
#include <kenshi/Character.h>
#include <kenshi/NavMesh.h>
#include <ogre/OgreRay.h>
#include <kenshi/util/UtilityT.h>
#include <kenshi/util/hand.h>
class MainBarGUI;
#include <kenshi/gui/MainBarGUI.h>
#include <kenshi/util/lektor.h>
#include <ogre/OgreSceneNode.h>
#include <ogre/OgreMovableObject.h>
#include <ogre/OgreSceneManager.h>
#include <ogre/OgreEntity.h>
#include <ogre/OgreMesh.h>
#include <kenshi/ResourceLoader.h>

namespace
{
    namespace Layout
    {
        const size_t PlayerInterface_camera = 0x30;      // CameraClass*
        const size_t PlayerInterface_currentFloor = 0x1E4;
        const size_t CameraClass_center = 0x58;          // Ogre::SceneNode*
        const size_t Building_physical = 0x228;          // PhysicsCollection*
        const size_t Collection_count = 0x08;            // uint32
        const size_t Collection_items = 0x10;            // PhysicalEntity**
        const size_t Entity_ent = 0x08;                  // Ogre::MovableObject*
        const size_t Entity_floor = 0x18;                // signed char
        const size_t Entity_partData = 0x28;             // GameData*
        const size_t GameData_name = 0x28;               // game std::string
        const size_t SceneNode_setVisible_slot = 0xC0 / 8;

        template <typename T> T get(const void* p, size_t off) { return *reinterpret_cast<const T*>(reinterpret_cast<const char*>(p) + off); }
        template <typename T> T* ptr(void* p, size_t off) { return reinterpret_cast<T*>(reinterpret_cast<char*>(p) + off); }

        // game std::string: buffer/pointer (16), size (8), capacity (8)
        bool startsWith(const void* gameString, const char* prefix)
        {
            size_t size = get<size_t>(gameString, 0x10);
            size_t cap = get<size_t>(gameString, 0x18);
            if (size > 4096 || cap < size) return false;
            const char* data = cap >= 16 ? get<const char*>(gameString, 0) : reinterpret_cast<const char*>(gameString);
            size_t n = std::strlen(prefix);
            return data && size >= n && std::memcmp(data, prefix, n) == 0;
        }
    }

    const char* CELLAR_TAG = "[cellar]";
    const bool DIAGNOSTICS = false;
    const float SPLIT_HEIGHT = 0.0f;   // building-local height: objects centred above it are hidden on floor -1
    const float SEARCH_RADIUS = 3000.0f;   // 300 m around each player character
    // 1.1 (28.11, Workshop: lag in big bases): characters closer than this to one already searched around share its
    // search (its radius grows by the same amount, so nothing within 300 m of any character is missed)
    const float CLUSTER_RADIUS = 500.0f;

    typedef void(__fastcall* SetCurrentFloorFn)(PlayerInterface*, int);
    typedef void(__fastcall* MainBarUpdateFn)(MainBarGUI*);
    typedef void(__fastcall* MainLoopFn)(GameWorld*, float);
    SetCurrentFloorFn g_origSetCurrentFloor = nullptr;
    MainBarUpdateFn g_origMainBarUpdate = nullptr;
    MainLoopFn g_origMainLoop = nullptr;
    // 2x: the interior list (inner walls, ground floor, stairs up) is drawn by the building's interior, not under its root
    // node (diag 19.11: their part entries have no Ogre object), so the node pass never hid the ground floor. On floor
    // -1 the interior graphics of cellar buildings are switched off with the game's own Building::loadInteriorGraphics;
    // leaving -1 gives each building back what the game last asked for.
    typedef void(__fastcall* LoadInteriorGraphicsFn)(Building*, bool);
    LoadInteriorGraphicsFn g_origLoadInteriorGraphics = nullptr;
    std::map<Building*, bool> g_interiorRequested;   // last state the game asked for (key only, never dereferenced)
    std::set<Building*> g_interiorForcedOff;

    PlayerInterface* g_player = nullptr;
    bool g_basementView = false;
    bool g_restorePending = false;
    bool g_scanReport = false;   // 1.1: one scene-scan line in the log per switch to -1
    bool g_loading = false;   // 1.1: a save is being loaded or the world reset - no scans, state is dropped
    lektor<RootObject*> g_found;   // reused buffer, filled by the game
    // GameWorld::getObjectsWithinSphere reads count at +8 and the array at +0x10
    static_assert(offsetof(lektor<RootObject*>, count) == 8, "lektor layout differs from the game");
    static_assert(offsetof(lektor<RootObject*>, stuff) == 0x10, "lektor layout differs from the game");

    // release (23.11): the working log only when VERBOSE; start-up lines through info()
    const bool VERBOSE = false;
    void log(const std::string& s) { if (VERBOSE) DebugLog("BasementFloors: " + s); }
    void info(const std::string& s) { DebugLog("BasementFloors: " + s); }

    bool cameraCentre(Ogre::Vector3& out)
    {
        if (!g_player) return false;
        void* cam = Layout::get<void*>(g_player, Layout::PlayerInterface_camera);
        if (!cam) return false;
        Ogre::SceneNode* centre = Layout::get<Ogre::SceneNode*>(cam, Layout::CameraClass_center);
        if (!centre) return false;
        out = centre->_getDerivedPosition();
        return true;
    }

    template <typename F> void forEachEntity(Building* b, F f)
    {
        void* phys = Layout::get<void*>(b, Layout::Building_physical);
        if (!phys) return;
        uint32_t count = Layout::get<uint32_t>(phys, Layout::Collection_count);
        void** items = Layout::get<void**>(phys, Layout::Collection_items);
        if (!items || count > 4096) return;
        for (uint32_t i = 0; i < count; ++i)
            if (items[i]) f(items[i]);
    }

    bool isCellarEntity(void* e)
    {
        void* data = Layout::get<void*>(e, Layout::Entity_partData);
        return data && Layout::startsWith(Layout::ptr<char>(data, Layout::GameData_name), CELLAR_TAG);
    }

    // "[cellar]" parts stay visible on floor -1; any part starting with "[cellar" (also "[cellar-host]",
    // the ground floor over the cellar) marks the building as having a cellar.
    bool marksCellarBuilding(void* e)
    {
        void* data = Layout::get<void*>(e, Layout::Entity_partData);
        return data && Layout::startsWith(Layout::ptr<char>(data, Layout::GameData_name), "[cellar");
    }

    bool hasCellar(Building* b)
    {
        bool found = false;
        forEachEntity(b, [&](void* e) { if (!found && marksCellarBuilding(e)) found = true; });
        return found;
    }

    std::string partName(void* e)
    {
        void* data = Layout::get<void*>(e, Layout::Entity_partData);
        if (!data) return "<no data>";
        const char* s = Layout::ptr<char>(data, Layout::GameData_name);
        size_t size = Layout::get<size_t>(s, 0x10), cap = Layout::get<size_t>(s, 0x18);
        if (size > 2000 || cap < size) return "<bad string>";   // 2k: footprint polygons live in floor part names
        return std::string(cap >= 16 ? Layout::get<const char*>(s, 0) : s, size);
    }

    // Visit cellar buildings near the player's characters. Pointers are used only within this call.
    // (The camera's scene node lives in the renderer's shifted frame - 0e logged (163, 1708, -394) next
    // to a building at (-30500, 1702, 13390) - so world-space searches start from character positions.)
    template <typename F> int forEachCellarBuilding(F f, bool diagnose = false)
    {
        if (!ou || !g_player) { if (diagnose) log("diag: no GameWorld or PlayerInterface"); return 0; }
        if (g_loading) return 0;
        const lektor<Character*>& chars = g_player->getAllPlayerCharacters();
        std::unordered_set<Building*> seen;
        std::vector<Ogre::Vector3> centres;
        int n = 0;
        for (uint32_t ci = 0; ci < chars.size() && ci < 256; ++ci)
        {
            Character* ch = chars.stuff[ci];
            if (!ch) continue;
            Ogre::Vector3 c = ch->_NV_getPosition();
            bool covered = false;
            for (const Ogre::Vector3& q : centres)
                if ((c - q).squaredLength() < CLUSTER_RADIUS * CLUSTER_RADIUS) { covered = true; break; }
            if (covered) continue;
            centres.push_back(c);
            g_found.clear();
            ou->getObjectsWithinSphere(g_found, c, SEARCH_RADIUS + CLUSTER_RADIUS, BUILDING, 256, nullptr);
            if (diagnose && ci < 3)
            {
                std::ostringstream s; s << "diag: character " << ci << " at " << c.x << " " << c.y << " " << c.z << ", buildings in sphere " << g_found.size();
                log(s.str());
            }
            for (uint32_t i = 0; i < g_found.size(); ++i)
            {
                Building* b = reinterpret_cast<Building*>(g_found.stuff[i]);
                if (!b || !seen.insert(b).second) continue;
                bool cellar = hasCellar(b);
                if (diagnose && (cellar || seen.size() <= 5))
                {
                    std::ostringstream s; int k = 0; s << "diag:  building" << (cellar ? " WITH CELLAR" : "") << " parts:";
                    forEachEntity(b, [&](void* e) { if (k++ < 8) s << " [" << (int)Layout::get<signed char>(e, Layout::Entity_floor) << "] " << partName(e) << ";"; });
                    log(s.str());
                }
                if (cellar) { f(b); ++n; }
            }
        }
        if (diagnose) { std::ostringstream s; s << "diag: " << chars.size() << " player characters, " << seen.size() << " buildings checked, " << n << " with cellar"; log(s.str()); }
        return n;
    }

    void setNodeVisible(void* e, bool vis)
    {
        Ogre::MovableObject* mo = Layout::get<Ogre::MovableObject*>(e, Layout::Entity_ent);
        if (!mo) return;
        Ogre::SceneNode* node = mo->getParentSceneNode();
        if (!node) return;
        // The game calls SceneNode::setVisible(bool, bool cascade) through vtable slot 0xC0
        // (Building::setFloorVisibility); the bundled Ogre header puts it at 0xC8.
        typedef void(__fastcall* SetVisibleFn)(Ogre::SceneNode*, bool, bool);
        void** vtable = *reinterpret_cast<void***>(node);
        reinterpret_cast<SetVisibleFn>(vtable[Layout::SceneNode_setVisible_slot])(node, vis, true);
    }

    // Ogre scene-graph access through OgreMain_x64.dll exports: the bundled Ogre headers implement
    // these inline against a class layout that does not match the game's Ogre build.
    struct OgreApi
    {
        typedef size_t(__fastcall* CountFn)(const void*);
        typedef void* (__fastcall* IndexFn)(void*, size_t);
        typedef bool(__fastcall* BoolFn)(const void*);
        CountFn numChildren = nullptr, numAttached = nullptr;
        IndexFn getChild = nullptr, getAttached = nullptr;
        typedef void* (__fastcall* ParentFn)(const void*);
        ParentFn getParent = nullptr;   // 2z: Node::getParent
        BoolFn getVisible = nullptr;
        typedef unsigned char(__fastcall* QueueFn)(const void*);
        QueueFn getRenderQueueGroup = nullptr;
        struct Aabb { float cx, cy, cz, hx, hy, hz; };              // Ogre::Aabb: centre, half size
        typedef Aabb* (__fastcall* AabbFn)(void*, Aabb*);
        AabbFn getWorldAabb = nullptr;
        AabbFn getLocalAabb = nullptr;   // 2b: bounds in the object's own frame (world bounds grow on tilted buildings)
        typedef void(__fastcall* SetVisFn)(void*, bool);
        SetVisFn setVisible = nullptr;     // 1.1: MovableObject::setVisible (scene scan)
        typedef void* (__fastcall* SkelFn)(const void*);
        SkelFn getSkeleton = nullptr;      // 1.1: Entity::getSkeleton (characters are never hidden by the scene scan)
        bool ok = false;
        void init()
        {
            HMODULE m = GetModuleHandleA("OgreMain_x64.dll");
            if (!m) return;
            numChildren = (CountFn)GetProcAddress(m, "?numChildren@Node@Ogre@@QEBA_KXZ");
            getChild = (IndexFn)GetProcAddress(m, "?getChild@Node@Ogre@@QEAAPEAV12@_K@Z");
            getParent = (ParentFn)GetProcAddress(m, "?getParent@Node@Ogre@@QEBAPEAV12@XZ");
            numAttached = (CountFn)GetProcAddress(m, "?numAttachedObjects@SceneNode@Ogre@@QEBA_KXZ");
            getAttached = (IndexFn)GetProcAddress(m, "?getAttachedObject@SceneNode@Ogre@@QEAAPEAVMovableObject@2@_K@Z");
            getVisible = (BoolFn)GetProcAddress(m, "?getVisible@MovableObject@Ogre@@QEBA_NXZ");
            getRenderQueueGroup = (QueueFn)GetProcAddress(m, "?getRenderQueueGroup@MovableObject@Ogre@@QEBAEXZ");
            getWorldAabb = (AabbFn)GetProcAddress(m, "?getWorldAabbUpdated@MovableObject@Ogre@@QEAA?AUAabb@2@XZ");
            getLocalAabb = (AabbFn)GetProcAddress(m, "?getLocalAabb@MovableObject@Ogre@@QEBA?AUAabb@2@XZ");
            setVisible = (SetVisFn)GetProcAddress(m, "?setVisible@MovableObject@Ogre@@QEAAX_N@Z");
            getSkeleton = (SkelFn)GetProcAddress(m, "?getSkeleton@Entity@Ogre@@QEBAPEAVOldSkeletonInstance@2@XZ");
            ok = numChildren && getChild && numAttached && getAttached && getVisible && getRenderQueueGroup && getWorldAabb;
        }
    } g_ogre;

    void setSceneNodeVisible(void* node, bool vis, bool cascade)
    {
        typedef void(__fastcall* SetVisibleFn)(void*, bool, bool);
        void** vtable = *reinterpret_cast<void***>(node);
        reinterpret_cast<SetVisibleFn>(vtable[Layout::SceneNode_setVisible_slot])(node, vis, cascade);
    }

    bool anyAttachedVisible(void* node)
    {
        size_t n = g_ogre.numAttached(node);
        for (size_t i = 0; i < n && i < 64; ++i)
        {
            void* mo = g_ogre.getAttached(node, i);
            if (mo && g_ogre.getVisible(mo)) return true;
        }
        return false;
    }

    // The interior mask (terrain clipping) is drawn in render queues 16-17 (RENDER_QUEUE_STENCIL,
    // see data/materials/common/interiormask.material). Hiding it brings the terrain back over the
    // cellar (0p: the character "under the ground" on floor -1), so such nodes are never touched.
    bool isMaskNode(void* node)
    {
        size_t n = g_ogre.numAttached(node);
        for (size_t i = 0; i < n && i < 64; ++i)
        {
            void* mo = g_ogre.getAttached(node, i);
            if (!mo) continue;
            unsigned char q = g_ogre.getRenderQueueGroup(mo);
            if (q == 16 || q == 17) return true;
        }
        return false;
    }

    // Height of the centre of a node's objects in the building's own frame (+inf if none).
    // 0q compared world heights: on a slope the tilted ground floor dipped below the threshold and
    // stayed visible on floor -1; in the local frame the tilt does not matter.
    float nodeLocalCentreY(void* node, const Ogre::Vector3& pos, const Ogre::Quaternion& inv,
                           const std::set<void*>& partTypes, bool& onlyParts)
    {
        // Only nodes whose objects are per-part entities (same vtable as the building's own part
        // entities) are touched. Instanced geometry is drawn by InstanceBatch objects shared by every
        // building using the same material (0r: the ground floor shared a batch with the stairs, so it
        // looked "low"; hiding batches would also hide other houses' floors).
        float best = 1e30f;
        onlyParts = true;
        size_t n = g_ogre.numAttached(node);
        if (!n) { onlyParts = false; return best; }
        for (size_t i = 0; i < n && i < 64; ++i)
        {
            void* mo = g_ogre.getAttached(node, i);
            if (!mo) continue;
            if (!partTypes.count(*reinterpret_cast<void**>(mo))) { onlyParts = false; return best; }
            OgreApi::Aabb a; g_ogre.getWorldAabb(mo, &a);
            if (!(a.hx < 1e6f)) continue;
            float y = (inv * (Ogre::Vector3(a.cx, a.cy, a.cz) - pos)).y;
            if (y < best) best = y;
        }
        return best;
    }

    template <typename F> void walkNodes(void* node, int depth, F f)
    {
        if (!node || depth > 10) return;
        f(node);
        size_t n = g_ogre.numChildren(node);
        for (size_t i = 0; i < n && i < 1024; ++i) walkNodes(g_ogre.getChild(node, i), depth + 1, f);
    }

    std::set<void*> g_hiddenNodes;
    bool g_logView = false;
    bool g_inBuildFloorButton = false;   // BuildModeWindow::changeFloorButtonDown is running
    int g_traceLogBudget = 0;        // build-mode trace lines on floor -1 (reset when -1 is switched on)
    int g_pickLogBudget = 0;         // diagnostic lines left for the picking filter (reset when -1 is switched on)          // log the node decisions once, when floor -1 is switched on   // nodes this plugin hid; shown again when leaving floor -1

    // Basement view: in cellar buildings hide every scene node (parts, interior list, furniture under
    // the building) except the nodes of "[cellar]" parts. Leaving the view shows again exactly the
    // nodes this plugin hid, so whatever the game itself hides stays hidden.
    std::set<void*> g_lowHidden;   // 1f: cellar parts of "[wide]" buildings hidden on floors 0+

    bool isWideCellar(Building* b);

    // 1f: off floor -1 the room of a cellar entrance is hidden. On a slope the terrain over the room can
    // be lower than the room's ceiling, and its walls stuck out of the ground.
    void hideLowParts()
    {
        forEachCellarBuilding([&](Building* b) {
            if (!isWideCellar(b)) return;
            Ogre::SceneNode* rootNode = b->getRootNode();
            if (!rootNode) return;
            std::set<void*> nodes, partTypes;
            forEachEntity(b, [&](void* e) {
                Ogre::MovableObject* mo = Layout::get<Ogre::MovableObject*>(e, Layout::Entity_ent);
                if (mo) partTypes.insert(*reinterpret_cast<void**>(mo));
                Ogre::SceneNode* node = mo ? mo->getParentSceneNode() : nullptr;
                if (node) nodes.insert(node);
            });
            walkNodes(rootNode, 0, [&](void* n) { nodes.insert(n); });
            Ogre::Vector3 pos = rootNode->_getDerivedPosition();
            typedef Ogre::Quaternion* (__fastcall* GetOrientationFn)(void*, Ogre::Quaternion*);
            Ogre::Quaternion rot;
            reinterpret_cast<GetOrientationFn>((*reinterpret_cast<void***>(b))[0xC0 / 8])(b, &rot);
            Ogre::Quaternion inv = rot.Inverse();
            int hidden = 0, skipped = 0;
            for (void* n : nodes)
            {
                size_t cnt = g_ogre.numAttached(n);
                if (!cnt || isMaskNode(n)) continue;
                // 1g: hidden only when EVERY object on the node is under the ground (top below -2). 1f took the
                // lowest centre, and the hut's inner walls, on one node with the stairs, went too.
                bool low = true, parts = true;
                for (size_t i = 0; i < cnt && i < 64 && low && parts; ++i)
                {
                    void* mo = g_ogre.getAttached(n, i);
                    if (!mo) continue;
                    if (!partTypes.count(*reinterpret_cast<void**>(mo))) { parts = false; break; }
                    OgreApi::Aabb a; g_ogre.getWorldAabb(mo, &a);
                    if (!(a.hx < 1e6f)) { low = false; break; }
                    float top = -1e30f;
                    for (int c = 0; c < 8; ++c)
                    {
                        Ogre::Vector3 w(a.cx + ((c & 1) ? a.hx : -a.hx), a.cy + ((c & 2) ? a.hy : -a.hy), a.cz + ((c & 4) ? a.hz : -a.hz));
                        top = std::max(top, (inv * (w - pos)).y);
                    }
                    if (top >= SPLIT_HEIGHT - 2.0f) low = false;
                }
                if (!parts) { ++skipped; continue; }
                if (low && anyAttachedVisible(n)) { setSceneNodeVisible(n, false, false); g_lowHidden.insert(n); ++hidden; }
            }
            static int budget = 10;
            if (hidden && budget > 0) { --budget; std::ostringstream s; s << "low parts hidden: " << hidden << " (other-type nodes " << skipped << ")"; log(s.str()); }
        });
    }

    void applyAbove(bool basement);
    float cellarSplit(Building* b);   // 2ac: defined after cellarBox()

    // 2y: the part entries of a building's interior object, read defensively (its class is not in KenshiLib; it is read
    // with the Building layout: vtable inside the game module, part collection at 0x228, root node at 0x200). Returns
    // the number of entries copied, 0 if anything does not look right.
    static bool inOgreModule(void* p)   // a vtable of an Ogre class
    {
        static uintptr_t lo = 0, hi = 0;
        if (!lo)
        {
            unsigned char* base = reinterpret_cast<unsigned char*>(GetModuleHandleA("OgreMain_x64.dll"));
            if (!base) return false;
            IMAGE_NT_HEADERS* nt = reinterpret_cast<IMAGE_NT_HEADERS*>(base + reinterpret_cast<IMAGE_DOS_HEADER*>(base)->e_lfanew);
            lo = reinterpret_cast<uintptr_t>(base); hi = lo + nt->OptionalHeader.SizeOfImage;
        }
        uintptr_t v = reinterpret_cast<uintptr_t>(p);
        return v >= lo && v < hi;
    }
    static bool inGameModule(void* p)
    {
        static uintptr_t lo = 0, hi = 0;
        if (!lo)
        {
            unsigned char* base = reinterpret_cast<unsigned char*>(GetModuleHandleA(nullptr));
            IMAGE_NT_HEADERS* nt = reinterpret_cast<IMAGE_NT_HEADERS*>(base + reinterpret_cast<IMAGE_DOS_HEADER*>(base)->e_lfanew);
            lo = reinterpret_cast<uintptr_t>(base); hi = lo + nt->OptionalHeader.SizeOfImage;
        }
        uintptr_t v = reinterpret_cast<uintptr_t>(p);
        return v >= lo && v < hi;
    }
    static int readInteriorPartsRaw(void* b, void** out, int maxOut, void** rootOut, void* nodeVtable)
    {
        __try
        {
            void* in = *reinterpret_cast<void**>(reinterpret_cast<char*>(b) + 0x1F0);
            if (!in || in == b) return 0;
            void* vt = *reinterpret_cast<void**>(in);
            if (!inGameModule(vt)) return 0;
            *rootOut = *reinterpret_cast<void**>(reinterpret_cast<char*>(in) + 0x200);
            void* phys = *reinterpret_cast<void**>(reinterpret_cast<char*>(in) + Layout::Building_physical);
            if (!phys) return 0;
            uint32_t count = *reinterpret_cast<uint32_t*>(reinterpret_cast<char*>(phys) + Layout::Collection_count);
            void** items = *reinterpret_cast<void***>(reinterpret_cast<char*>(phys) + Layout::Collection_items);
            if (!items || count > 4096) return 0;
            int n = 0;
            for (uint32_t i = 0; i < count && n < maxOut; ++i)
            {
                void* e = items[i];
                if (!e) continue;
                void* data = *reinterpret_cast<void**>(reinterpret_cast<char*>(e) + Layout::Entity_partData);
                if (!data) continue;
                volatile char c = *reinterpret_cast<char*>(data); (void)c;   // readable
                out[n++] = e;
            }
            if (*rootOut && *reinterpret_cast<void**>(*rootOut) != nodeVtable) *rootOut = nullptr;   // must be a SceneNode like the building's
            return n;
        }
        __except (EXCEPTION_EXECUTE_HANDLER) { *rootOut = nullptr; return 0; }
    }
    int readInteriorParts(Building* b, void** out, int maxOut, void** rootOut)
    {
        *rootOut = nullptr;
        void* root = b->getRootNode();
        if (!root) return 0;
        return readInteriorPartsRaw(b, out, maxOut, rootOut, *reinterpret_cast<void**>(root));
    }

    void applyView(bool basement)
    {
        applyAbove(basement);
        if (!g_ogre.ok) return;
        static int diagBuildings = 0;   // 2x: diagnostic, view decisions of the first buildings, once per switch to -1
        if (VERBOSE && basement && g_logView) diagBuildings = 4;
        forEachCellarBuilding([&](Building* b) {
            const float split = cellarSplit(b);   // 2ac
            // 2x (interior graphics off) dropped: it took the interior mask with it - on -1 the terrain covered the cellar.
            std::set<void*> cellarNodes, nodes, partTypes;
            std::map<void*, std::string> nodeNames;   // 2x: diagnostic
            const bool diag = basement && g_logView && diagBuildings > 0;
            if (diag) --diagBuildings;
            forEachEntity(b, [&](void* e) {
                Ogre::MovableObject* mo = Layout::get<Ogre::MovableObject*>(e, Layout::Entity_ent);
                if (mo) partTypes.insert(*reinterpret_cast<void**>(mo));   // Entity / InstancedEntity vtables
                Ogre::SceneNode* node = mo ? mo->getParentSceneNode() : nullptr;
                if (diag)
                {
                    std::string pn = partName(e); if (pn.size() > 60) pn = pn.substr(0, 60);
                    std::ostringstream s; s << "  part '" << pn << "' obj=" << (void*)mo << " vt=" << (mo ? *reinterpret_cast<void**>(mo) : nullptr)
                                            << " node=" << (void*)node << (mo && g_ogre.getVisible(mo) ? " vis" : " invis");
                    log(s.str());
                    if (node) nodeNames[node] += pn.substr(0, 40) + "; ";
                }
                if (!node) return;
                nodes.insert(node);
                if (isCellarEntity(e)) cellarNodes.insert(node);
            });
            walkNodes(b->getRootNode(), 0, [&](void* n) { nodes.insert(n); });
            // 2y: the interior list (inner walls, ground floor, stairs up) is drawn by the building's interior object
            // (Building::myInterior, 0x1F0), which keeps its own part collection (0x228) and root node (0x200) like a
            // building; the building's own entries for those parts have no Ogre object (diag 19.11). Its parts go through
            // the same rule below; its mask node is recognised by its render queue and kept.
            {
                void* ents[512]; void* iroot = nullptr;
                int ni = readInteriorParts(b, ents, 512, &iroot);
                for (int k = 0; k < ni; ++k)
                {
                    void* e = ents[k];
                    Ogre::MovableObject* mo = Layout::get<Ogre::MovableObject*>(e, Layout::Entity_ent);
                    if (!mo || !inOgreModule(*reinterpret_cast<void**>(mo))) continue;
                    partTypes.insert(*reinterpret_cast<void**>(mo));
                    Ogre::SceneNode* node = mo->getParentSceneNode();
                    if (diag)
                    {
                        std::string pn = partName(e); if (pn.size() > 60) pn = pn.substr(0, 60);
                        std::ostringstream s; s << "  interior part '" << pn << "' obj=" << (void*)mo << " node=" << (void*)node << (g_ogre.getVisible(mo) ? " vis" : " invis");
                        log(s.str());
                        if (node) nodeNames[node] += "[int] " + pn.substr(0, 40) + "; ";
                    }
                    if (!node) continue;
                    nodes.insert(node);
                    if (isCellarEntity(e)) cellarNodes.insert(node);
                }
                if (iroot) walkNodes(iroot, 0, [&](void* n) { nodes.insert(n); });
                if (diag) { std::ostringstream s; s << "  interior of building: " << ni << " entries, root " << iroot; log(s.str()); }
            }
            // 2z: myInterior holds no parts (2y log: 0 entries). The interior's graphics hang on a node of their own beside
            // the building's root node, at the same place. Siblings of the root at the root's position are walked too;
            // their objects count as parts when they are Ogre objects (Entity / InstancedEntity).
            if (g_ogre.getParent)
            {
                void* root = b->getRootNode();
                void* parent = root ? g_ogre.getParent(root) : nullptr;
                int found = 0, foundNodes = 0;
                if (parent)
                {
                    Ogre::Vector3 rp = reinterpret_cast<Ogre::SceneNode*>(root)->_getDerivedPosition();
                    size_t nc = g_ogre.numChildren(parent);
                    for (size_t i = 0; i < nc && i < 50000; ++i)
                    {
                        void* c = g_ogre.getChild(parent, i);
                        if (!c || c == root) continue;
                        Ogre::Vector3 cp = reinterpret_cast<Ogre::SceneNode*>(c)->_getDerivedPosition();
                        if ((cp - rp).squaredLength() > 0.25f) continue;
                        ++found;
                        walkNodes(c, 0, [&](void* n) {
                            nodes.insert(n); ++foundNodes;
                            size_t cnt = g_ogre.numAttached(n);
                            for (size_t j = 0; j < cnt && j < 64; ++j)
                            {
                                void* mo = g_ogre.getAttached(n, j);
                                if (mo && inOgreModule(*reinterpret_cast<void**>(mo))) partTypes.insert(*reinterpret_cast<void**>(mo));
                            }
                            if (diag && cnt) nodeNames[n] += "[beside root] ";
                        });
                    }
                }
                if (diag) { std::ostringstream s; s << "  nodes beside the root at its place: " << found << " (" << foundNodes << " nodes), siblings " << (parent ? g_ogre.numChildren(parent) : 0); log(s.str()); }
            }
            // Only what is centred above the cellar (building-local height > SPLIT_HEIGHT) is hidden:
            // ground floor, walls, roof. Cellar room, stairs, foundation and cellar furniture stay.
            // (0q: hiding every non-[cellar] node also hid the instanced geometry of the cellar room.)
            // Ogre bounds are in the renderer's shifted frame (0s: every node came out at about -3500),
            // so the reference point is the building's root scene node, not the game world position.
            Ogre::SceneNode* rootNode = b->getRootNode();
            if (!rootNode) return;
            Ogre::Vector3 pos = rootNode->_getDerivedPosition();
            typedef Ogre::Quaternion* (__fastcall* GetOrientationFn)(void*, Ogre::Quaternion*);
            Ogre::Quaternion rot;
            reinterpret_cast<GetOrientationFn>((*reinterpret_cast<void***>(b))[0xC0 / 8])(b, &rot);
            Ogre::Quaternion inv = rot.Inverse();
            for (void* n : nodes)
            {
                // nodes are looked up in live buildings only (a demolished building's nodes are gone)
                if (basement && g_lowHidden.count(n)) { setSceneNodeVisible(n, true, false); g_lowHidden.erase(n); }
                if (cellarNodes.count(n))
                {
                    if (basement) setSceneNodeVisible(n, true, false);
                    if (diag) { std::ostringstream s; s << "view: node " << n << " CELLAR keep: " << nodeNames[n]; log(s.str()); }
                    continue;
                }
                if (isMaskNode(n))
                {
                    if (basement && !anyAttachedVisible(n)) setSceneNodeVisible(n, true, false);
                    if (diag) { std::ostringstream s; s << "view: node " << n << " MASK keep: " << nodeNames[n]; log(s.str()); }
                    continue;
                }
                if (basement)
                {
                    bool onlyParts = false;
                    float y = nodeLocalCentreY(n, pos, inv, partTypes, onlyParts);
                    bool hide = onlyParts && y > split && anyAttachedVisible(n);
                    if (hide) { setSceneNodeVisible(n, false, false); g_hiddenNodes.insert(n); }
                    if (diag && g_ogre.numAttached(n))
                    {
                        std::ostringstream s; s << "view: node " << n << " objects=" << g_ogre.numAttached(n) << " part=" << onlyParts
                                                << " localY=" << (y > 1e29f ? 0 : y) << (hide ? " HIDE" : " keep") << " vt0=";
                        void* a0 = g_ogre.getAttached(n, 0); s << (a0 ? *reinterpret_cast<void**>(a0) : nullptr) << " : " << nodeNames[n];
                        log(s.str());
                    }
                }
                else if (g_hiddenNodes.count(n)) { setSceneNodeVisible(n, true, false); g_hiddenNodes.erase(n); }
            }
        });
        if (!basement) { g_hiddenNodes.clear(); g_interiorForcedOff.clear(); } else g_lowHidden.clear();
        g_logView = false;
    }

    // Navmesh probe (diagnostic): where does the navmesh exist inside a cellar building?
    // Local points are in the building's frame (Kenshi Y up); the Blender test model maps
    // Blender (x, y, z) -> Kenshi (x, z, -y); both signs of the horizontal axis are probed.
    void probeNavmesh(Building* b)
    {
        NavMesh* nav = ou ? Layout::get<NavMesh*>(ou, 0x4B0) : nullptr;   // GameWorld::navmesh
        if (!nav) { log("probe: no navmesh"); return; }
        Ogre::Vector3 pos = reinterpret_cast<RootObjectBase*>(b)->_NV_getPosition();
        typedef Ogre::Quaternion* (__fastcall* GetOrientationFn)(void*, Ogre::Quaternion*);
        Ogre::Quaternion rot;
        reinterpret_cast<GetOrientationFn>((*reinterpret_cast<void***>(b))[0xC0 / 8])(b, &rot);
        struct P { const char* name; float x, y, z; };
        const P pts[] = {
            { "ground floor, origin", 0, 5.5f, 0 }, { "ground floor, -z", -10, 5.5f, -40 }, { "ground floor, +z", -10, 5.5f, 40 },
            { "stairs middle -z", 23, -10.0f, -14 }, { "stairs middle +z", 23, -10.0f, 14 },
            { "floor before set-back stairs", 19, 5.5f, -2 }, { "set-back stairs middle", 19, -10.0f, -32 },
            { "cellar floor, origin", 0, -25.0f, 0 }, { "cellar centre -z", -2, -25.0f, -40 }, { "cellar centre +z", -2, -25.0f, 40 },
            { "cellar corner -z", -25, -25.0f, -85 }, { "cellar corner +z", -25, -25.0f, 85 } };
        std::string host;
        forEachEntity(b, [&](void* e) { std::string n = partName(e); if (n.compare(0, 13, "[cellar-host]") == 0) host = n; });
        std::ostringstream h; h << "probe: " << host << " | building at " << pos.x << " " << pos.y << " " << pos.z;
        log(h.str());
        // ASCII map of the navmesh over the footprint, in Blender model coordinates of the test shack:
        // columns x = -34..30 (left wall -> right wall), rows y = -18..96 (front/door -> back), two levels.
        // I = interior navmesh, E = exterior, . = none (within 3 units of the level).
        const float levels[2] = { 4.6f, -26.0f };
        const char* levelName[2] = { "ground floor z=4.6", "cellar floor z=-26" };
        for (int L = 0; L < 2; ++L)
        {
            log(std::string("map: ") + levelName[L] + "  (columns x -34..30 step 4, rows y -18..96 step 6)");
            for (float by = -18.0f; by <= 96.0f; by += 6.0f)
            {
                std::string row;
                for (float bx = -34.0f; bx <= 30.0f; bx += 4.0f)
                {
                    Ogre::Vector3 w = pos + rot * Ogre::Vector3(bx, levels[L] + 0.5f, -by);
                    Ogre::Vector3 out(0, 0, 0); unsigned int key = 0;
                    int r = nav->getClosestPoint(w, 3.0f, 0.0f, false, out, key);
                    row += !r ? '.' : (nav->isInterior(key) ? 'I' : 'E');
                }
                std::ostringstream s; s << "map: y=" << (by < 0 ? "" : " ") << (int)by << "\t" << row;
                log(s.str());
            }
        }
        // Vertical scan: in every cell query from +14 down to -30 (local height) and record the local
        // heights of the navmesh surfaces found. Map = highest INTERIOR surface per cell:
        // R above 8, F 2..8 (ground floor), s -22..2 (stairs), C below -22 (cellar), . none;
        // plus a histogram of interior/exterior surface heights (rounded) over the whole footprint.
        {
            Ogre::Quaternion inv = rot.Inverse();
            std::map<int, int> histI, histE;
            log("scan: highest interior surface per cell (R>8, F 2..8, s -22..2, C<-22)");
            for (float by = -18.0f; by <= 96.0f; by += 6.0f)
            {
                std::string row;
                for (float bx = -34.0f; bx <= 30.0f; bx += 4.0f)
                {
                    float top = -1e9f;
                    int lastI = 1 << 30, lastE = 1 << 30;
                    for (float z = 14.0f; z >= -30.0f; z -= 1.5f)
                    {
                        Ogre::Vector3 w = pos + rot * Ogre::Vector3(bx, z, -by), out(0, 0, 0); unsigned int key = 0;
                        if (!nav->getClosestPoint(w, 1.2f, 0.0f, false, out, key)) continue;
                        float h = (inv * (out - pos)).y;
                        int hi = (int)std::floor(h + 0.5f);
                        if (nav->isInterior(key)) { if (hi != lastI) { histI[hi]++; lastI = hi; } if (h > top) top = h; }
                        else if (hi != lastE) { histE[hi]++; lastE = hi; }
                    }
                    row += top < -1e8f ? '.' : top > 8 ? 'R' : top >= 2 ? 'F' : top >= -22 ? 's' : 'C';
                }
                std::ostringstream s; s << "scan: y=" << (by < 0 ? "" : " ") << (int)by << "\t" << row;
                log(s.str());
            }
            std::ostringstream hs; hs << "scan: interior heights:";
            for (auto& kv : histI) hs << " " << kv.first << "x" << kv.second;
            hs << " | exterior heights:";
            for (auto& kv : histE) hs << " " << kv.first << "x" << kv.second;
            log(hs.str());
        }
        for (const P& p : pts)
        {
            Ogre::Vector3 w = pos + rot * Ogre::Vector3(p.x, p.y, p.z);
            Ogre::Vector3 out(0, 0, 0); unsigned int key = 0;
            int r = nav->getClosestPoint(w, 6.0f, 0.0f, false, out, key);
            std::ostringstream s;
            s << "probe: " << p.name << " query y=" << w.y << " -> r=" << r;
            if (r) s << " hit y=" << out.y << " dist=" << (out - w).length() << " interior=" << (nav->isInterior(key) ? 1 : 0);
            log(s.str());
        }
    }

    // Comparison: is the floor of vanilla houses near the player interior navmesh?
    void probeVanillaFloors()
    {
        NavMesh* nav = ou ? Layout::get<NavMesh*>(ou, 0x4B0) : nullptr;
        if (!nav || !g_player) return;
        const lektor<Character*>& chars = g_player->getAllPlayerCharacters();
        if (!chars.size() || !chars.stuff[0]) return;
        g_found.clear();
        ou->getObjectsWithinSphere(g_found, chars.stuff[0]->_NV_getPosition(), 4000.0f, BUILDING, 400, nullptr);
        int shown = 0;
        for (uint32_t i = 0; i < g_found.size() && shown < 10; ++i)
        {
            Building* b = reinterpret_cast<Building*>(g_found.stuff[i]);
            if (!b || hasCellar(b)) continue;
            std::string first; int k = 0; bool house = false;
            forEachEntity(b, [&](void* e) {
                std::string n = partName(e);
                if (k++ < 2) first += n + "; ";
                if (n.find("Storm_Shack") != std::string::npos || n.find("Storm_House") != std::string::npos || n.find("hata") != std::string::npos || n.find("Boyko") != std::string::npos) house = true;
            });
            if (!house) continue;
            ++shown;
            Ogre::Vector3 pos = reinterpret_cast<RootObjectBase*>(b)->_NV_getPosition();
            std::ostringstream s; s << "probe vanilla: " << first;
            for (float dy : { 2.0f, 5.5f, 10.0f })
            {
                Ogre::Vector3 w = pos + Ogre::Vector3(0, dy, 0), out(0, 0, 0); unsigned int key = 0;
                int r = nav->getClosestPoint(w, 6.0f, 0.0f, false, out, key);
                s << " | +" << dy << ": " << (r ? (nav->isInterior(key) ? "interior" : "exterior") : "none");
                if (r) s << " y" << (out.y - pos.y);
            }
            log(s.str());
        }
    }

    void mapNavmesh(Building* b);
    bool g_autoBasement = false;   // floor -1 was switched on by a character going down, not by the button
    bool g_autoSuppressed = false; // floor -1 was left with the button while characters were still down there

    // Switch floor -1 on: the game floor stays 0 (it hides floors 1..3), this plugin hides the rest.
    bool enterBasementView(PlayerInterface* self, bool automatic)
    {
        int n = forEachCellarBuilding([](Building*) {}, VERBOSE && !automatic);
        if (n == 0) { if (!automatic) info("floor -1: no cellar building within 300 m of the player's characters, staying on floor 0"); return false; }
        g_basementView = true; g_autoBasement = automatic;
        std::ostringstream s; s << "basement view on" << (automatic ? " (character went down)" : "") << " - " << n << " cellar buildings near"; log(s.str());
        g_origSetCurrentFloor(self, 0);
        if (g_inBuildFloorButton) *Layout::ptr<int>(self, Layout::PlayerInterface_currentFloor) = -1;   // label "-1"
        g_logView = true;
        g_scanReport = true;   // 1.1
        g_pickLogBudget = DIAGNOSTICS ? 30 : 0;
        g_traceLogBudget = VERBOSE ? 25 : 0;
        applyView(true);
        if (DIAGNOSTICS && !automatic) { forEachCellarBuilding([](Building* b) { probeNavmesh(b); }); probeVanillaFloors(); }
        if (VERBOSE && !automatic) forEachCellarBuilding([](Building* b) { mapNavmesh(b); });
        return true;
    }

    void leaveBasementView(PlayerInterface* self, int floor, bool automatic)
    {
        g_basementView = false; g_autoBasement = false; g_restorePending = true;
        log(automatic ? "basement view off (characters came up)" : "basement view off");
        g_origSetCurrentFloor(self, floor);
    }

    void __fastcall hookSetCurrentFloor(PlayerInterface* self, int floor)
    {
        g_player = self;
        if (g_basementView)
        {
            if (floor < 0) { g_basementView = false; if (!enterBasementView(self, false)) { g_restorePending = true; g_origSetCurrentFloor(self, 0); } return; }   // 1.1: at -1 already - apply it again
            leaveBasementView(self, 0, false);                         // "up" from -1 gives 0+1 -> floor 0
            g_autoSuppressed = true;   // 0w: the auto switch put -1 back 0.2 s later; wait until they come up
            return;
        }
        if (floor < 0)
        {
            log("floor down requested at floor 0");
            if (enterBasementView(self, false)) return;
        }
        g_origSetCurrentFloor(self, floor);
    }

    void __fastcall hookMainBarUpdate(MainBarGUI* self)
    {
        if (g_basementView && g_player)
        {
            int* cf = Layout::ptr<int>(g_player, Layout::PlayerInterface_currentFloor);
            int saved = *cf;
            *cf = -1;                       // the label reads "Floor -1"
            g_origMainBarUpdate(self);
            *cf = saved;
            return;
        }
        g_origMainBarUpdate(self);
    }


    // ---- mouse picking on floor -1 ----------------------------------------------------------
    // Vanilla (PlayerInterface::mouseScan): UtilityT::mouseTraceAll returns every hit along the
    // mouse ray (PhysHitItem: hand +0, collision group +0x20, distance +0x24, 0x28 bytes); hits on
    // building floors above the floor shown (UtilityT::getFloorNumber(group) >
    // Town::getBuildingFloorVisibility) are skipped. Our cellar shares floor 0 with the ground floor
    // and its walkable surface is one collision mesh, so on floor -1 the ray stops on the hidden ground
    // floor. Here, in cellar buildings, every hit above the cellar ceiling and inside the cellar
    // footprint is dropped (ground floor, terrain, walls), and the building's own hit is moved to
    // where the ray meets the cellar floor - the game then sees an ordinary click on the building floor.
    typedef void(__fastcall* MouseTraceAllFn)(void* result, unsigned int group);
    MouseTraceAllFn g_origMouseTraceAll = nullptr;

    lektor<RootObject*> g_near;
    // x0..z1: the cellar room (2h: from the "[cellar] ... floor" part - an L-shaped house's mask box also
    // covers ground outside the house); hx0..hz1: the whole house (interior mask), for hiding things above.
    // 2i: the room can be several rectangles (one "[cellar] ... floor" part each) - an L-shaped house's cellar
    // fills the L; x0..z1 is then their bounding box, and in() tests the rectangles themselves.
    struct CellarBox
    {
        Building* b; Ogre::Vector3 pos, shift; Ogre::Quaternion inv; float x0, x1, z0, z1, floorY, hx0, hx1, hz0, hz1;
        float rooms[64][4]; int nrooms = 0;
        // 2k: exact outline from a floor part named "... {poly:x,z;x,z;...}" (building frame); wins over rectangles
        float poly[128][2]; int npoly = 0;
        // 2ac: building-local height above which floor -1 hides things and clicks go to the cellar floor. 0 for houses and
        // the tower (cellar floor below the origin, the 0 used since stage 0); a cellar above the origin (outposts on a
        // podium: origin at the podium foot) gets its own line, 24 units over its floor (rooms are 24+ high).
        float split = 0.0f;
        bool in(float x, float z) const
        {
            if (npoly >= 3)
            {
                bool c = false;
                for (int i = 0, j = npoly - 1; i < npoly; j = i++)
                {
                    float xi = poly[i][0], zi = poly[i][1], xj = poly[j][0], zj = poly[j][1];
                    if ((zi > z) != (zj > z) && x < xi + (z - zi) * (xj - xi) / (zj - zi)) c = !c;
                }
                return c;
            }
            if (!nrooms) return x >= x0 && x <= x1 && z >= z0 && z <= z1;
            for (int i = 0; i < nrooms; ++i)
                if (x >= rooms[i][0] && x <= rooms[i][1] && z >= rooms[i][2] && z <= rooms[i][3]) return true;
            return false;
        }
    };

    // The 8 corners of an object's bounds in the building's frame. 2b: the world AABB of a part on a
    // building tilted ~8 deg on a slope grew so much that the Storm House cellar floor came out at -46
    // instead of -26 (furniture placed under the floor: "must be placed inside a building") and the
    // footprint at +-80 instead of +-70. Local bounds are carried through the object's scene node.
    template <typename F> bool forCorners(void* mo, const Ogre::Vector3& pos, const Ogre::Quaternion& inv, F f)
    {
        OgreApi::Aabb a;
        Ogre::SceneNode* node = reinterpret_cast<Ogre::MovableObject*>(mo)->getParentSceneNode();
        if (g_ogre.getLocalAabb && node)
        {
            g_ogre.getLocalAabb(mo, &a);
            if (!(a.hx < 1e5f) || a.hx < 0) return false;
            Ogre::Vector3 np = node->_getDerivedPosition(), ns = node->_getDerivedScale();
            Ogre::Quaternion nq = node->_getDerivedOrientation();
            for (int c = 0; c < 8; ++c)
            {
                Ogre::Vector3 lc(a.cx + ((c & 1) ? a.hx : -a.hx), a.cy + ((c & 2) ? a.hy : -a.hy), a.cz + ((c & 4) ? a.hz : -a.hz));
                f(inv * (np + nq * (ns * lc) - pos));
            }
            return true;
        }
        g_ogre.getWorldAabb(mo, &a);
        if (!(a.hx < 1e5f) || a.hx <= 0) return false;
        for (int c = 0; c < 8; ++c)
            f(inv * (Ogre::Vector3(a.cx + ((c & 1) ? a.hx : -a.hx), a.cy + ((c & 2) ? a.hy : -a.hy), a.cz + ((c & 4) ? a.hz : -a.hz)) - pos));
        return true;
    }

    bool cellarBox(Building* b, CellarBox& box)
    {
        Ogre::SceneNode* root = b->getRootNode();
        if (!root) return false;
        box.b = b; box.pos = root->_getDerivedPosition();
        typedef Ogre::Quaternion* (__fastcall* GetOrientationFn)(void*, Ogre::Quaternion*);
        Ogre::Quaternion rot;
        reinterpret_cast<GetOrientationFn>((*reinterpret_cast<void***>(b))[0xC0 / 8])(b, &rot);
        box.inv = rot.Inverse();
        // UtilityT::getMouseRay works in game world coordinates, Ogre bounds in the renderer's shifted
        // frame (0u log: hits came out ~(29000, 3100, -16600) away); shift = world - render.
        box.shift = reinterpret_cast<RootObjectBase*>(b)->_NV_getPosition() - box.pos;
        // Footprint: all the building's parts (walls, base); floor: bottom of the [cellar] parts (the
        // stairs - the cellar room is drawn by an instance batch whose own bounds cannot be read).
        box.x0 = box.z0 = box.floorY = 1e30f; box.x1 = box.z1 = -1e30f;
        box.nrooms = 0; box.npoly = 0;
        bool any = false;
        forEachEntity(b, [&](void* e) {
            Ogre::MovableObject* mo = Layout::get<Ogre::MovableObject*>(e, Layout::Entity_ent);
            if (!mo) return;
            bool cellar = isCellarEntity(e);
            std::string pname = cellar ? partName(e) : std::string();
            bool roomFloor = cellar && pname.find(" floor") != std::string::npos && box.nrooms < 64;
            size_t pp = cellar ? pname.find("{poly:") : std::string::npos;
            if (pp != std::string::npos && box.npoly == 0)
            {
                const char* c = pname.c_str() + pp + 6;
                while (*c && *c != '}' && box.npoly < 128)
                {
                    char* end = nullptr;
                    float x = std::strtof(c, &end); if (end == c || *end != ',') break;
                    c = end + 1;
                    float z = std::strtof(c, &end); if (end == c) break;
                    box.poly[box.npoly][0] = x; box.poly[box.npoly][1] = z; ++box.npoly;
                    c = end; if (*c == ';') ++c;
                }
                if (box.npoly < 3) box.npoly = 0;
            }
            float rx0 = 1e30f, rx1 = -1e30f, rz0 = 1e30f, rz1 = -1e30f;
            forCorners(mo, box.pos, box.inv, [&](const Ogre::Vector3& l) {
                box.x0 = std::min(box.x0, l.x); box.x1 = std::max(box.x1, l.x);
                box.z0 = std::min(box.z0, l.z); box.z1 = std::max(box.z1, l.z);
                if (cellar) { box.floorY = std::min(box.floorY, l.y); any = true; }
                if (roomFloor) { rx0 = std::min(rx0, l.x); rx1 = std::max(rx1, l.x); rz0 = std::min(rz0, l.z); rz1 = std::max(rz1, l.z); }
            });
            if (roomFloor && rx1 > rx0 && rz1 > rz0)
            { float* q = box.rooms[box.nrooms++]; q[0] = rx0; q[1] = rx1; q[2] = rz0; q[3] = rz1; }
        });
        // The interior mask covers the whole cellar (for an entrance building also the room under the open
        // ground beyond the hut), so when it can be read it defines the footprint.
        float mx0 = 1e30f, mx1 = -1e30f, mz0 = 1e30f, mz1 = -1e30f;
        walkNodes(root, 0, [&](void* n) {
            if (!isMaskNode(n)) return;
            size_t cnt = g_ogre.numAttached(n);
            for (size_t i = 0; i < cnt && i < 64; ++i)
            {
                void* mo = g_ogre.getAttached(n, i);
                if (!mo) continue;
                forCorners(mo, box.pos, box.inv, [&](const Ogre::Vector3& l) {
                    mx0 = std::min(mx0, l.x); mx1 = std::max(mx1, l.x); mz0 = std::min(mz0, l.z); mz1 = std::max(mz1, l.z);
                });
            }
        });
        if (mx1 > mx0 && mz1 > mz0) { box.x0 = mx0; box.x1 = mx1; box.z0 = mz0; box.z1 = mz1; }
        box.hx0 = box.x0; box.hx1 = box.x1; box.hz0 = box.z0; box.hz1 = box.z1;
        if (box.npoly >= 3)   // the room itself: bounding box of its outline
        {
            box.x0 = box.z0 = 1e30f; box.x1 = box.z1 = -1e30f;
            for (int i = 0; i < box.npoly; ++i)
            {
                box.x0 = std::min(box.x0, box.poly[i][0]); box.x1 = std::max(box.x1, box.poly[i][0]);
                box.z0 = std::min(box.z0, box.poly[i][1]); box.z1 = std::max(box.z1, box.poly[i][1]);
            }
        }
        else if (box.nrooms)   // the room itself: bounding box of its rectangles
        {
            box.x0 = box.z0 = 1e30f; box.x1 = box.z1 = -1e30f;
            for (int i = 0; i < box.nrooms; ++i)
            {
                box.x0 = std::min(box.x0, box.rooms[i][0]); box.x1 = std::max(box.x1, box.rooms[i][1]);
                box.z0 = std::min(box.z0, box.rooms[i][2]); box.z1 = std::max(box.z1, box.rooms[i][3]);
            }
        }
        box.floorY += g_ogre.getLocalAabb ? 0.3f : 2.0f;   // just above the cellar floor (world bounds: padded)
        box.split = box.floorY > 0.0f ? box.floorY + 24.0f : SPLIT_HEIGHT;
        return any;
    }

    float cellarSplit(Building* b)
    {
        CellarBox box;
        return cellarBox(b, box) ? box.split : SPLIT_HEIGHT;
    }

    // 2c: navmesh map around a cellar building, in its own frame, written when floor -1 is switched on
    // with the button (2b: Storm House on a slope - engineers stop building, nobody passes the door).
    // Per cell: ground-floor level (local y ~4.5) and cellar level; I = interior, E = exterior, . = none.
    void mapNavmeshCore(const char* tag, const CellarBox& bx)
    {
        NavMesh* nav = ou ? Layout::get<NavMesh*>(ou, 0x4B0) : nullptr;
        if (!nav) return;
        Ogre::Quaternion rot = bx.inv.Inverse();
        Ogre::Vector3 origin = bx.pos + bx.shift;   // game world
        std::ostringstream h; h << "navmap " << tag << ": footprint x " << bx.x0 << ".." << bx.x1 << " z " << bx.z0 << ".." << bx.z1 << " lower level " << bx.floorY
                                << " | columns x from " << (bx.x0 - 32) << " step 8, rows z step 8; two maps: ground floor | lower level";
        log(h.str());
        const float levels[2] = { 4.5f, bx.floorY };
        for (float z = bx.z1 + 48; z >= bx.z0 - 32; z -= 8.0f)
        {
            std::string row[2];
            for (int L = 0; L < 2; ++L)
                for (float x = bx.x0 - 32; x <= bx.x1 + 32; x += 8.0f)
                {
                    Ogre::Vector3 w = origin + rot * Ogre::Vector3(x, levels[L], z), out(0, 0, 0); unsigned int key = 0;
                    int r = nav->getClosestPoint(w, 3.0f, 0.0f, false, out, key);
                    bool inside = bx.in(x, z);
                    char c = !r ? '.' : (nav->isInterior(key) ? 'I' : 'E');
                    row[L] += (inside || c != '.') ? c : ' ';
                }
            std::ostringstream s; s << "navmap " << tag << ": z=" << (int)z << "	" << row[0] << "   |   " << row[1];
            log(s.str());
        }
        // the terrain under the footprint: how far above the ground floor does it reach (slopes)
        float hi = -1e9f, lo = 1e9f;
        for (float z = bx.z0; z <= bx.z1; z += 10.0f)
            for (float x = bx.x0; x <= bx.x1; x += 10.0f)
            {
                Ogre::Vector3 w = origin + rot * Ogre::Vector3(x, 0, z);
                float t = UtilityT::getTerrainHeight(w.x, w.z) - origin.y;
                hi = std::max(hi, t); lo = std::min(lo, t);
            }
        std::ostringstream t; t << "navmap " << tag << ": terrain under the footprint, relative to the building origin: " << lo << " .. " << hi;
        log(t.str());
    }

    void mapNavmesh(Building* b)
    {
        CellarBox bx;
        if (!cellarBox(b, bx)) return;
        mapNavmeshCore("cellar", bx);
        // 2e: the same map around the nearest vanilla Storm House (its stairs-up interior part names it)
        Ogre::Vector3 c = reinterpret_cast<RootObjectBase*>(b)->_NV_getPosition();
        g_near.clear();
        ou->getObjectsWithinSphere(g_near, c, 2500.0f, BUILDING, 256, nullptr);
        for (uint32_t i = 0; i < g_near.size(); ++i)
        {
            Building* o = reinterpret_cast<Building*>(g_near.stuff[i]);
            if (!o || o == b || hasCellar(o)) continue;
            bool storm = false;
            forEachEntity(o, [&](void* e) { if (partName(e).find("Storm_House_01_Interior") != std::string::npos) storm = true; });
            if (!storm) continue;
            CellarBox v; v.b = o;
            Ogre::SceneNode* root = o->getRootNode();
            if (!root) continue;
            v.pos = root->_getDerivedPosition();
            typedef Ogre::Quaternion* (__fastcall* GetOrientationFn)(void*, Ogre::Quaternion*);
            Ogre::Quaternion rot;
            reinterpret_cast<GetOrientationFn>((*reinterpret_cast<void***>(o))[0xC0 / 8])(o, &rot);
            v.inv = rot.Inverse();
            v.shift = reinterpret_cast<RootObjectBase*>(o)->_NV_getPosition() - v.pos;
            v.x0 = -70.22f; v.x1 = 69.7f; v.z0 = -68.61f; v.z1 = 69.41f; v.floorY = -25.5f;
            mapNavmeshCore("vanilla", v);
            break;
        }
    }

    // 1g: on floor -1 other buildings standing over a cellar (furniture on the hut floor, a stove on the
    // ground over the room) are hidden too, as vanilla hides upper floors. Leaving -1 shows again only
    // the ones this plugin hid and that are still found near a cellar (a demolished one is never touched).
    std::set<void*> g_aboveHidden;

    void applyAbove(bool basement)
    {
        if (!g_ogre.ok || !ou) return;
        if (!basement && g_aboveHidden.empty()) return;
        forEachCellarBuilding([&](Building* b) {
            CellarBox bx;
            if (!cellarBox(b, bx)) return;
            g_near.clear();
            ou->getObjectsWithinSphere(g_near, reinterpret_cast<RootObjectBase*>(b)->_NV_getPosition(), 300.0f, BUILDING, 256, nullptr);
            for (uint32_t i = 0; i < g_near.size(); ++i)
            {
                Building* o = reinterpret_cast<Building*>(g_near.stuff[i]);
                if (!o || o == b) continue;
                Ogre::SceneNode* root = o->getRootNode();
                if (!root) continue;
                if (!basement)
                {
                    if (g_aboveHidden.erase(root)) setSceneNodeVisible(root, true, true);
                    continue;
                }
                if (hasCellar(o)) continue;
                Ogre::Vector3 l = bx.inv * (root->_getDerivedPosition() - bx.pos);
                if (l.x < bx.hx0 || l.x > bx.hx1 || l.z < bx.hz0 || l.z > bx.hz1 || l.y <= bx.split - 3.0f) continue;
                if (!g_aboveHidden.count(root) || anyAttachedVisible(root)) { setSceneNodeVisible(root, false, true); g_aboveHidden.insert(root); }
            }
        });
        if (!basement) g_aboveHidden.clear();
    }

    // "[wide]" on a part: the cellar reaches beyond the building (a cellar entrance). Its interior mask
    // then also covers open ground, so it is shown only on floor -1 - on other floors it would cut a
    // hole into the terrain over the room.
    bool isWideCellar(Building* b)
    {
        bool wide = false;
        forEachEntity(b, [&](void* e) { if (!wide && partName(e).find("[wide]") != std::string::npos) wide = true; });
        return wide;
    }

    void setWideMasks(bool visible)
    {
        forEachCellarBuilding([&](Building* b) {
            if (!isWideCellar(b)) return;
            walkNodes(b->getRootNode(), 0, [&](void* n) {
                if (!isMaskNode(n)) return;
                if (anyAttachedVisible(n) != visible)
                {
                    setSceneNodeVisible(n, visible, false);
                    static int budget = 20;   // the game re-showing the mask would log here repeatedly
                    if (budget > 0) { --budget; log(visible ? "wide mask shown" : "wide mask hidden"); }
                }
            });
        });
    }

    void __fastcall hookMouseTraceAll(void* result, unsigned int group)
    {
        g_origMouseTraceAll(result, group);
        if (!g_basementView || !g_ogre.ok || !result) return;
        uint32_t& count = *Layout::ptr<uint32_t>(result, 0x08);
        char* items = Layout::get<char*>(result, 0x10);
        if (!items || !count || count > 4096) return;
        const size_t STRIDE = 0x28;
        std::vector<CellarBox> boxes;
        forEachCellarBuilding([&](Building* b) { CellarBox box; if (cellarBox(b, box)) boxes.push_back(box); });
        if (boxes.empty()) return;
        Ogre::Ray ray = UtilityT::getMouseRay();
        bool logIt = g_pickLogBudget > 0;
        if (logIt)
        {
            std::ostringstream s; s << "pick: " << count << " hits, " << boxes.size() << " cellar boxes; box0 x " << boxes[0].x0 << ".." << boxes[0].x1
                                    << " z " << boxes[0].z0 << ".." << boxes[0].z1 << " floor " << boxes[0].floorY;
            log(s.str()); --g_pickLogBudget;
        }
        std::vector<char> kept; kept.reserve(count * STRIDE);
        std::vector<std::pair<float, std::vector<char>>> extra;
        for (uint32_t i = 0; i < count; ++i)
        {
            char* it = items + i * STRIDE;
            float dist = *reinterpret_cast<float*>(it + 0x24);
            Ogre::Vector3 p = ray.getOrigin() - boxes[0].shift + ray.getDirection() * dist;   // render frame
            bool drop = false;
            for (CellarBox& bx : boxes)
            {
                Ogre::Vector3 l = bx.inv * (p - bx.pos);
                if (!bx.in(l.x, l.z) || l.y <= bx.split) continue;
                drop = true;
                // the building's own hit (its walkable mesh) becomes the point on the cellar floor
                Building* hb = reinterpret_cast<hand*>(it)->getBuilding();
                if (hb == bx.b)
                {
                    Ogre::Vector3 lo = bx.inv * (ray.getOrigin() - bx.shift - bx.pos), ld = bx.inv * ray.getDirection();
                    if (ld.y < -1e-4f)
                    {
                        float t = (bx.floorY - lo.y) / ld.y;
                        Ogre::Vector3 q = lo + ld * t;
                        if (t > dist && bx.in(q.x, q.z))
                        {
                            std::vector<char> copy(it, it + STRIDE);
                            *reinterpret_cast<float*>(copy.data() + 0x24) = t;
                            extra.push_back(std::make_pair(t, copy));
                        }
                    }
                }
                break;
            }
            if (logIt && g_pickLogBudget > 0)
            {
                Ogre::Vector3 l = boxes[0].inv * (p - boxes[0].pos);
                Building* hb = reinterpret_cast<hand*>(it)->getBuilding();
                std::ostringstream s; s << "pick:  hit " << i << " dist " << dist << " local " << l.x << " " << l.y << " " << l.z
                                        << (hb == boxes[0].b ? " [cellar building]" : hb ? " [other building]" : " [no building]") << (drop ? " DROP" : " keep");
                log(s.str()); --g_pickLogBudget;
            }
            if (!drop) kept.insert(kept.end(), it, it + STRIDE);
        }
        size_t n = kept.size() / STRIDE;
        if (n == count && extra.empty()) return;
        for (auto& e : extra) { kept.insert(kept.end(), e.second.begin(), e.second.end()); ++n; }
        if (n > count) return;   // never grow the game's buffer (cannot happen: each extra replaces a dropped hit)
        // keep the nearest-first order the game expects
        std::vector<size_t> order(n);
        for (size_t i = 0; i < n; ++i) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return *reinterpret_cast<float*>(&kept[a * STRIDE + 0x24]) < *reinterpret_cast<float*>(&kept[b * STRIDE + 0x24]); });
        for (size_t i = 0; i < n; ++i) std::memcpy(items + i * STRIDE, &kept[order[i] * STRIDE], STRIDE);
        count = (uint32_t)n;
    }

    // Auto switch: a selected player character inside a cellar (below its ceiling, within the building)
    // turns floor -1 on; when no selected character is down there any more, floor -1 switched on this
    // way is turned off again. A floor -1 chosen with the button is left alone. Hysteresis: "down"
    // below -5 units (0.5 m under the cellar ceiling line), "up" above 0.
    lektor<RootObject*> g_selected;
    float g_autoTimer = 0.0f;
    float g_wideTimer = 0.0f;

    int selectedCharactersInCellar(float limit)
    {
        if (!g_player || !g_ogre.ok) return 0;
        g_selected.clear();
        g_player->getAllSelectedObjects(g_selected, CHARACTER);
        if (!g_selected.size()) return 0;
        std::vector<CellarBox> boxes;
        forEachCellarBuilding([&](Building* b) { CellarBox box; if (cellarBox(b, box)) boxes.push_back(box); });
        int n = 0;
        for (uint32_t i = 0; i < g_selected.size() && i < 256; ++i)
        {
            Character* c = reinterpret_cast<Character*>(g_selected.stuff[i]);
            if (!c) continue;
            Ogre::Vector3 w = c->_NV_getPosition();
            for (CellarBox& bx : boxes)
            {
                Ogre::Vector3 l = bx.inv * ((w - bx.shift) - bx.pos);
                if (bx.in(l.x, l.z) && l.y < bx.split + limit) { ++n; break; }   // 2ac: limit relative to the split line
            }
        }
        return n;
    }

    void autoSwitch(float time)
    {
        g_autoTimer += time;
        if (g_autoTimer < 0.25f) return;
        g_autoTimer = 0.0f;
        if (!g_player) return;
        if (!g_basementView)
        {
            if (g_autoSuppressed) { if (selectedCharactersInCellar(0.0f) == 0) g_autoSuppressed = false; }
            else if (selectedCharactersInCellar(-5.0f) > 0) enterBasementView(g_player, true);
        }
        else if (g_autoBasement && selectedCharactersInCellar(0.0f) == 0)
            leaveBasementView(g_player, 0, true);
    }


    // ---- build mode on floor -1 -----------------------------------------------------------------
    // Placing buildings/furniture traces the cursor with UtilityT::mouseTrace (one chosen hit, with the
    // game's own floor filter), not mouseTraceAll. On floor -1 a hit above the cellar ceiling inside a
    // cellar footprint is moved to where the cursor ray meets the cellar floor, on the cellar building.
    // physHit: hit +7, position +8 (world), normal +0x14, distance +0x20, hitObject (hand, 0x20) +0x30,
    // _hitObjectUnsafePtr +0x58.
    typedef void(__fastcall* MouseTraceFn)(void* hit, const void* mouse, unsigned int group);
    MouseTraceFn g_origMouseTrace = nullptr;

    void __fastcall hookMouseTrace(void* hit, const void* mouse, unsigned int group)
    {
        g_origMouseTrace(hit, mouse, group);
        if (!g_ogre.ok || !hit || !Layout::get<bool>(hit, 0x07)) return;
        Ogre::Vector3 posWorld = Layout::get<Ogre::Vector3>(hit, 0x08);
        // 1.1: off floor -1 only a hit under the terrain can be a cellar hit - no building search for the rest
        if (!g_basementView && posWorld.y >= UtilityT::getTerrainHeight(posWorld.x, posWorld.z) - 1.5f) return;
        std::vector<CellarBox> boxes;
        forEachCellarBuilding([&](Building* b) { CellarBox box; if (cellarBox(b, box)) boxes.push_back(box); });
        if (boxes.empty()) return;
        if (!g_basementView)
        {
            // On floors 0+ the cursor must not reach the cellar (vanilla: no placing on floors that are
            // not shown). 1e checked the hit object (+0x58) and never fired; 1f: a hit inside a cellar
            // footprint more than 1.5 units under the terrain is no hit - build mode then places on the
            // ground, as on open land.
            for (CellarBox& bx : boxes)
            {
                Ogre::Vector3 l = bx.inv * ((posWorld - bx.shift) - bx.pos);
                if (!bx.in(l.x, l.z)) continue;
                float ground = UtilityT::getTerrainHeight(posWorld.x, posWorld.z);
                bool under = posWorld.y < ground - 1.5f;
                static int budget = 12;
                if (budget > 0) { --budget; std::ostringstream s; s << "trace off -1: local y " << l.y << " hit y " << posWorld.y << " terrain " << ground << (under ? " -> no hit" : " keep"); log(s.str()); }
                if (under) *Layout::ptr<bool>(hit, 0x07) = false;
                return;
            }
            return;
        }
        Ogre::Ray ray = UtilityT::getMouseRay();
        static Ogre::Vector3 lastLogged(0, 0, 0);
        bool logged = false;
        if (g_traceLogBudget > 0 && (posWorld - lastLogged).length() > 10.0f)
        {
            lastLogged = posWorld; logged = true;
            // 2a diagnostics (Storm House: "must be placed inside a building" on -1): the raw hit record
            --g_traceLogBudget;
            Ogre::Vector3 l = boxes[0].inv * ((posWorld - boxes[0].shift) - boxes[0].pos);
            std::ostringstream s; s << "trace -1: group " << group << " local " << l.x << " " << l.y << " " << l.z << " floorY " << boxes[0].floorY
                                    << " obj " << (Layout::get<void*>(hit, 0x58) == boxes[0].b ? "cellar building" : Layout::get<void*>(hit, 0x58) ? "other" : "none") << " raw";
            const unsigned char* raw = reinterpret_cast<const unsigned char*>(hit);
            for (int i = 0; i < 0x60; i += 4) s << (i % 16 ? " " : " | ") << std::hex << *reinterpret_cast<const uint32_t*>(raw + i) << std::dec;
            log(s.str());
        }
        for (CellarBox& bx : boxes)
        {
            Ogre::Vector3 l = bx.inv * ((posWorld - bx.shift) - bx.pos);
            if (!bx.in(l.x, l.z) || l.y <= bx.split) continue;
            Ogre::Vector3 lo = bx.inv * (ray.getOrigin() - bx.shift - bx.pos), ld = bx.inv * ray.getDirection();
            if (ld.y > -1e-4f) { if (logged) log("trace -1:  ray not downwards"); return; }
            float t = (bx.floorY - lo.y) / ld.y;
            Ogre::Vector3 q = lo + ld * t;
            if (logged) { std::ostringstream s; s << "trace -1:  cellar floor point " << q.x << " " << q.y << " " << q.z << " t " << t << " box x " << bx.x0 << ".." << bx.x1 << " z " << bx.z0 << ".." << bx.z1; log(s.str()); }
            if (t <= 0 || !bx.in(q.x, q.z)) return;
            Ogre::Quaternion rot = bx.inv.Inverse();
            *Layout::ptr<Ogre::Vector3>(hit, 0x08) = ray.getOrigin() + ray.getDirection() * t;   // world
            *Layout::ptr<Ogre::Vector3>(hit, 0x14) = rot * Ogre::Vector3(0, 1, 0);
            *Layout::ptr<float>(hit, 0x20) = t;
            std::memcpy(Layout::ptr<char>(hit, 0x30), &reinterpret_cast<RootObjectBase*>(bx.b)->getHandle(), 0x20);
            *Layout::ptr<void*>(hit, 0x58) = bx.b;
            return;
        }
    }

    // The build-mode floor label is read from PlayerInterface::currentFloor right after the button
    // handler switched the floor; while that handler runs, a switch to -1 leaves -1 in the field.
    typedef void(__fastcall* FloorButtonFn)(void* self, void* widget);
    FloorButtonFn g_origBuildFloorDown = nullptr;

    void __fastcall hookBuildFloorDown(void* self, void* widget)
    {
        g_inBuildFloorButton = true;
        g_origBuildFloorDown(self, widget);
        g_inBuildFloorButton = false;
        if (g_basementView && g_player) *Layout::ptr<int>(g_player, Layout::PlayerInterface_currentFloor) = 0;
    }


    // BuildModeWindow::update (not exported) writes "Floor {currentFloor}" into the build panel every
    // frame; it reads the field only for that label, so it sees -1 for the duration of the call.
    typedef void(__fastcall* BuildWindowUpdateFn)(void* self);
    BuildWindowUpdateFn g_origBuildWindowUpdate = nullptr;

    void __fastcall hookBuildWindowUpdate(void* self)
    {
        if (g_basementView && g_player)
        {
            int* cf = Layout::ptr<int>(g_player, Layout::PlayerInterface_currentFloor);
            int saved = *cf; *cf = -1;
            g_origBuildWindowUpdate(self);
            *cf = saved;
            return;
        }
        g_origBuildWindowUpdate(self);
    }

    // 2x: while floor -1 is on, the game may not switch a cellar building's interior back on
    void __fastcall hookLoadInteriorGraphics(Building* b, bool on)
    {
        g_interiorRequested[b] = on;
        if (on && g_basementView && b && g_interiorForcedOff.count(b)) { g_origLoadInteriorGraphics(b, false); return; }
        g_origLoadInteriorGraphics(b, on);
    }

    // 1.1 (28.11, Workshop: "floor -1 no longer displays after quickload / after saving"): everything this plugin keeps
    // between frames - the floor -1 switch, the auto switch, the lists of nodes it hid - belongs to one loaded world.
    // A load or a world reset drops it; node pointers of the old world are never touched again.
    PlayerInterface* g_worldPlayer = nullptr;   // GameWorld::player as last seen in the main loop
    bool g_anyWide = false;                     // a "[wide]" cellar building was near at the last check
    float g_wideCheckTimer = 0.0f;

    // ---- 1.1: scene scan (28.11, after a load floor 0 stayed on -1) ----------------------------------------------
    // A house built in this session has its ground floor, inner walls and stairs among its own parts; a house loaded
    // from a save (or placed with the editor) draws them as entities that are not in its part list (obj=0 there, 19.11)
    // - the node pass above never sees them. On floor -1 every Entity of the world scene is checked: centred inside a
    // cellar house's footprint and above its split line -> hidden. Kept: the cellar's own parts, the interior mask
    // (render queue 16-17), anything with a skeleton or hanging on a node with a skeleton entity (characters, their gear).
    std::set<void*> g_sceneHidden;

    Ogre::SceneManager* worldScene()
    {
        ResourceLoader* rl = ResourceLoader::getInstance();
        return rl ? Layout::get<Ogre::SceneManager*>(rl, 0x98) : nullptr;
    }

    bool nodeHasSkeleton(void* node)
    {
        size_t n = g_ogre.numAttached(node);
        for (size_t i = 0; i < n && i < 64; ++i)
        {
            void* o = g_ogre.getAttached(node, i);
            if (o && g_ogre.getSkeleton(o)) return true;
        }
        return false;
    }

    bool onCharacter(void* node)
    {
        if (nodeHasSkeleton(node)) return true;
        if (!g_ogre.getParent) return false;
        void* n = node;
        for (int up = 0; up < 2; ++up)
        {
            void* parent = g_ogre.getParent(n);
            if (!parent || !g_ogre.getParent(parent)) return false;   // n hangs on the scene root: stop
            if (nodeHasSkeleton(parent)) return true;
            // 1.1f: no sibling search - after a load the house interior hangs on the same parent as the characters
            // (log 28.11: 1.1e kept the whole ground floor)
            n = parent;
        }
        return false;
    }

    void applySceneScan(bool basement)
    {
        if (!g_ogre.ok || !g_ogre.setVisible || !g_ogre.getSkeleton) return;
        if (!basement && g_sceneHidden.empty()) return;
        Ogre::SceneManager* mgr = worldScene();
        if (!mgr) return;
        std::vector<CellarBox> boxes;
        std::unordered_set<void*> cellarObjects;
        if (basement)
        {
            forEachCellarBuilding([&](Building* b) {
                CellarBox box; if (cellarBox(b, box)) boxes.push_back(box);
                forEachEntity(b, [&](void* e) { if (isCellarEntity(e)) { void* mo = Layout::get<void*>(e, Layout::Entity_ent); if (mo) cellarObjects.insert(mo); } });
            });
            if (boxes.empty()) return;
        }
        int hiddenNow = 0; std::set<std::string> names;
        auto it = mgr->getMovableObjectIterator("Entity");
        while (it.hasMoreElements())
        {
            Ogre::MovableObject* mo = it.getNext();
            if (!mo) continue;
            if (!basement)
            {
                if (g_sceneHidden.count(mo)) g_ogre.setVisible(mo, true);
                continue;
            }
            if (cellarObjects.count(mo) || !g_ogre.getVisible(mo)) continue;
            unsigned char q = g_ogre.getRenderQueueGroup(mo);
            if (q == 16 || q == 17) continue;
            OgreApi::Aabb a; g_ogre.getWorldAabb(mo, &a);
            if (!(a.hx < 1e6f)) continue;
            Ogre::Vector3 c(a.cx, a.cy, a.cz);
            for (const CellarBox& bx : boxes)
            {
                Ogre::Vector3 l = bx.inv * (c - bx.pos);
                if (l.y <= bx.split || l.x < bx.hx0 - 2.0f || l.x > bx.hx1 + 2.0f || l.z < bx.hz0 - 2.0f || l.z > bx.hz1 + 2.0f) continue;
                const float size = (bx.hx1 - bx.hx0) + (bx.hz1 - bx.hz0); if (a.hx > size || a.hz > size) break;   // bigger than the house: not its part
                if (g_ogre.getSkeleton(mo)) break;
                // 1.1e (28.11, user: things lying on floor 0 must be hidden on -1, a blinking weapon is the lesser evil):
                // no size rule. Character gear: a skeleton on the object's node, on one of its two parent nodes or on
                // (1.1f) only on the nodes themselves (the scene root is never searched).
                Ogre::SceneNode* node = mo->getParentSceneNode();
                if (node && onCharacter(node)) break;
                {   // 1.1f: build-mode markers (log 28.11: rotate.mesh was hidden)
                    Ogre::Entity* ent = static_cast<Ogre::Entity*>(mo);
                    if (!ent->getMesh().isNull())
                    {
                        const std::string& mn = ent->getMesh()->getName();
                        if (mn == "rotate.mesh" || mn == "position.mesh") break;
                    }
                }
                g_ogre.setVisible(mo, false); g_sceneHidden.insert(mo); ++hiddenNow;
                if (g_scanReport && names.size() < 16)
                {
                    Ogre::Entity* ent = static_cast<Ogre::Entity*>(mo);
                    names.insert(ent->getMesh().isNull() ? std::string("<no mesh>") : std::string(ent->getMesh()->getName()));
                }
                break;
            }
        }
        if (!basement) { g_sceneHidden.clear(); return; }
        // the interior of a just loaded house appears a few frames after the switch: report the first frame that hid
        // something, or after 300 frames
        static int waitFrames = 0;
        if (g_scanReport && hiddenNow == 0 && ++waitFrames < 300) return;
        if (g_scanReport)
        {
            g_scanReport = false; waitFrames = 0;
            std::ostringstream s; s << "floor -1 scene scan: " << boxes.size() << " cellar houses, hid " << hiddenNow << " objects:";
            for (const std::string& n : names) s << " " << n;
            info(s.str());
        }
    }

    void resetState(const char* why)
    {
        g_sceneHidden.clear(); g_scanReport = false;
        g_basementView = false; g_autoBasement = false; g_autoSuppressed = false; g_restorePending = false;
        g_hiddenNodes.clear(); g_lowHidden.clear(); g_aboveHidden.clear();
        g_interiorForcedOff.clear(); g_interiorRequested.clear();
        g_autoTimer = 0.0f; g_wideTimer = 0.0f; g_wideCheckTimer = 0.0f; g_anyWide = false;
        info(std::string("floor -1 state reset (") + why + ")");
    }

    typedef void(__fastcall* ResetGameFn)(GameWorld*);
    ResetGameFn g_origResetGame = nullptr;
    void __fastcall hookResetGame(GameWorld* world)
    {
        g_origResetGame(world);
        resetState("world reset");
    }

    void __fastcall hookMainLoop(GameWorld* world, float time)
    {
        g_origMainLoop(world, time);
        if (!world) return;
        if (world->isLoadingFromASaveGame())
        {
            if (!g_loading) resetState("loading a save");
            g_loading = true;
            return;
        }
        if (g_loading) { g_loading = false; resetState("save loaded"); }
        PlayerInterface* p = Layout::get<PlayerInterface*>(world, 0x580);   // GameWorld::player
        if (p && p != g_worldPlayer)
        {
            if (g_worldPlayer) resetState("new player interface");
            g_worldPlayer = p; g_player = p;
        }
        if (!g_player) g_player = p;
        autoSwitch(time);
        if (g_basementView) { applyView(true); applySceneScan(true); }
        else
        {
            if (g_restorePending) { applyView(false); applySceneScan(false); g_restorePending = false; g_wideTimer = 1.0f; g_wideCheckTimer = 2.0f; }
            // 1.1: the release has no "[wide]" buildings; look for them every 2 s, keep their masks every 0.1 s only if found
            g_wideCheckTimer += time;
            if (g_wideCheckTimer >= 2.0f && g_ogre.ok)
            {
                g_wideCheckTimer = 0.0f; bool any = false;
                forEachCellarBuilding([&](Building* b) { if (!any && isWideCellar(b)) any = true; });
                g_anyWide = any;
            }
            g_wideTimer += time;
            if (g_anyWide && g_wideTimer >= 0.1f && g_ogre.ok) { g_wideTimer = 0.0f; setWideMasks(false); hideLowParts(); }
        }
    }

    // Address of the only occurrence of `pat` in the executable's .text, or 0.
    uintptr_t findUnique(const unsigned char* pat, size_t len, const char* mask = nullptr)
    {
        unsigned char* base = reinterpret_cast<unsigned char*>(GetModuleHandleA(nullptr));
        IMAGE_NT_HEADERS* nt = reinterpret_cast<IMAGE_NT_HEADERS*>(base + reinterpret_cast<IMAGE_DOS_HEADER*>(base)->e_lfanew);
        IMAGE_SECTION_HEADER* sec = IMAGE_FIRST_SECTION(nt);
        for (unsigned i = 0; i < nt->FileHeader.NumberOfSections; ++i, ++sec)
        {
            if (std::memcmp(sec->Name, ".text", 5) != 0) continue;
            unsigned char* p = base + sec->VirtualAddress;
            size_t n = sec->Misc.VirtualSize;
            uintptr_t hit = 0;
            for (size_t k = 0; k + len <= n; ++k)
            {
                if (p[k] != pat[0]) continue;
                if (mask) { size_t j = 0; for (; j < len; ++j) if (mask[j] == 'x' && p[k + j] != pat[j]) break; if (j < len) continue; }
                else if (std::memcmp(p + k, pat, len) != 0) continue;
                if (hit) return 0;          // not unique
                hit = reinterpret_cast<uintptr_t>(p + k);
            }
            if (hit)
            {
                std::ostringstream s; s << "found pattern at exe+0x" << std::hex << (hit - reinterpret_cast<uintptr_t>(base)); log(s.str());
            }
            return hit;
        }
        return 0;
    }

    // Game address of a function exported by KenshiLib.dll (decorated name), or 0.
    intptr_t kenshiLibAddress(const char* decorated)
    {
        HMODULE kl = GetModuleHandleA("KenshiLib.dll");
        FARPROC p = kl ? GetProcAddress(kl, decorated) : nullptr;
        return p ? KenshiLib::GetRealAddress(reinterpret_cast<void*>(p)) : 0;
    }

    template <typename T> bool hook(intptr_t addr, void* detour, T** orig, const char* name)
    {
        if (!addr) { ErrorLog(std::string("BasementFloors: cannot resolve ") + name); return false; }
        if (KenshiLib::AddHook(addr, detour, orig) != KenshiLib::SUCCESS) { ErrorLog(std::string("BasementFloors: hook failed ") + name); return false; }
        log(std::string("hooked ") + name);
        return true;
    }
}

__declspec(dllexport) void startPlugin()
{
    info("startPlugin");
    g_ogre.init();
    info(g_ogre.ok ? "Ogre scene-graph exports found" : "Ogre scene-graph exports MISSING - floor -1 view disabled");
    if (KenshiLib::GetKenshiVersion().GetVersion() != "1.0.65")
    {
        ErrorLog("BasementFloors: unsupported Kenshi version " + KenshiLib::GetKenshiVersion().GetVersion());
        return;
    }
    // The KenshiLib.dll shipped with RE_Kenshi 0.3.5 does not export PlayerInterface::setCurrentFloor,
    // and the installed kenshi_x64.exe is a different build from RE_Kenshi's reference copy (the function
    // is at RVA 0x7F3530 here, 0x7F2990 there), so the function is found by its whole body:
    //   currentFloor(0x1E4) = clamp(floor, 0, 3); ret     -- 59 bytes, no relative addresses, unique.
    {
        static const unsigned char body[] = {
            0x48,0x8D,0x44,0x24,0x08,0x83,0xFA,0x03,0xC7,0x44,0x24,0x10,0x03,0x00,0x00,0x00,
            0x89,0x54,0x24,0x08,0x4C,0x8D,0x44,0x24,0x10,0xC7,0x44,0x24,0x18,0x00,0x00,0x00,
            0x00,0x4C,0x0F,0x4E,0xC0,0x48,0x8D,0x44,0x24,0x18,0x41,0x83,0x38,0x00,0x49,0x0F,
            0x4D,0xC0,0x8B,0x00,0x89,0x81,0xE4,0x01,0x00,0x00,0xC3 };
        uintptr_t found = findUnique(body, sizeof(body));
        if (found)
            hook((intptr_t)found, (void*)hookSetCurrentFloor, &g_origSetCurrentFloor, "PlayerInterface::setCurrentFloor");
        else
            ErrorLog("BasementFloors: PlayerInterface::setCurrentFloor not found (or not unique) in this kenshi_x64.exe; floor -1 disabled");
    }
    // &Class::method compiles to a jump stub inside this DLL (no whole-program optimisation here),
    // which GetRealAddress rejects; pass KenshiLib.dll's own export instead.
    {
        // BuildModeWindow::update: body from "mov rdi, rcx" up to the currentFloor read; the rip-relative
        // displacement of the PlayerInterface global is masked. The function starts 0x34 bytes earlier.
        static const unsigned char body[] = {
            0x48,0x8B,0xF9,0x48,0x8B,0x81,0xA0,0x00,0x00,0x00,0x83,0x78,0x08,0x00,0x0F,0x97,0xC3,0x48,0x8B,0x89,
            0x40,0x01,0x00,0x00,0x48,0x8B,0x01,0x0F,0xB6,0xD3,0xFF,0x50,0x28,0x48,0x8B,0x8F,0x48,0x01,0x00,0x00,
            0x48,0x8B,0x01,0x0F,0xB6,0xD3,0xFF,0x50,0x28,0x4C,0x8B,0x1D,0x00,0x00,0x00,0x00,0x41,0x8B,0x83,0xE4,
            0x01,0x00,0x00 };
        static const char mask[] = "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx????xxxxxxx";
        uintptr_t found = findUnique(body, sizeof(body), mask);
        if (found) hook((intptr_t)(found - 0x34), (void*)hookBuildWindowUpdate, &g_origBuildWindowUpdate, "BuildModeWindow::update");
        else ErrorLog("BasementFloors: BuildModeWindow::update not found; build panel label stays at 0 on floor -1");
    }
    hook(kenshiLibAddress("?resetGame@GameWorld@@QEAAXXZ"), (void*)hookResetGame, &g_origResetGame, "GameWorld::resetGame");   // 1.1
    hook(kenshiLibAddress("?_NV_update@MainBarGUI@@QEAAXXZ"), (void*)hookMainBarUpdate, &g_origMainBarUpdate, "MainBarGUI::update");
    hook(kenshiLibAddress("?_NV_mainLoop_GPUSensitiveStuff@GameWorld@@QEAAXM@Z"), (void*)hookMainLoop, &g_origMainLoop, "GameWorld::mainLoop_GPUSensitiveStuff");
    hook(kenshiLibAddress("?mouseTraceAll@UtilityT@@SAXAEAV?$lektor@UPhysHitItem@@@@I@Z"), (void*)hookMouseTraceAll, &g_origMouseTraceAll, "UtilityT::mouseTraceAll");
    hook(kenshiLibAddress("?mouseTrace@UtilityT@@SAXAEAVphysHit@@AEBVVector2@Ogre@@I@Z"), (void*)hookMouseTrace, &g_origMouseTrace, "UtilityT::mouseTrace");
    hook(kenshiLibAddress("?changeFloorButtonDown@BuildModeWindow@@QEAAXPEAVWidget@MyGUI@@@Z"), (void*)hookBuildFloorDown, &g_origBuildFloorDown, "BuildModeWindow::changeFloorButtonDown");
}

BOOL APIENTRY DllMain(HMODULE, DWORD, LPVOID) { return TRUE; }
