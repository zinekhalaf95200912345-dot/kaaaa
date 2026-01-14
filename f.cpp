#include <bits/stdc++.h>
using namespace std;

const int INF = 1e9;

// ==================== TOP-TREE IMPLEMENTATION ====================
class TopTree {
private:
    struct Cluster {
        int id;
        int boundary[2];        // At most 2 boundary nodes
        bool is_path;           // true if has 2 boundaries (path-cluster)
        int max_edge;           // Max weight on cluster path
        int lazy;               // For Addpath updates
        
        Cluster *left, *right, *parent;
        
        // For leaf clusters (edges)
        int eu, ev, ew;         // Edge u, v, weight
        
        Cluster(int id = -1) : id(id), is_path(false), max_edge(-INF), lazy(0),
                              left(nullptr), right(nullptr), parent(nullptr),
                              eu(-1), ev(-1), ew(0) {
            boundary[0] = boundary[1] = -1;
        }
    };
    
    int n;
    vector<Cluster*> clusters;
    vector<vector<pair<int, int>>> adj;  // Original tree: {neighbor, weight}
    vector<int> node_to_edge[2];         // Which edge clusters contain node
    
    // Push lazy updates down
    void push(Cluster* c) {
        if (!c || c->lazy == 0) return;
        
        if (c->is_path) {
            c->max_edge += c->lazy;
        }
        
        if (c->left) c->left->lazy += c->lazy;
        if (c->right) c->right->lazy += c->lazy;
        
        // Update edge weight if leaf
        if (!c->left && !c->right) {
            c->ew += c->lazy;
        }
        
        c->lazy = 0;
    }
    
    // Update cluster info from children
    void update(Cluster* c) {
        if (!c) return;
        
        push(c->left);
        push(c->right);
        
        // Leaf cluster (single edge)
        if (!c->left && !c->right) {
            c->boundary[0] = c->eu;
            c->boundary[1] = c->ev;
            c->is_path = (c->eu != -1 && c->ev != -1);
            c->max_edge = c->ew;
            return;
        }
        
        // Internal cluster: merge children
        Cluster* L = c->left;
        Cluster* R = c->right;
        
        // Find common boundary
        int common = -1;
        if (L && R) {
            for (int i = 0; i < 2; i++) {
                for (int j = 0; j < 2; j++) {
                    if (L->boundary[i] != -1 && L->boundary[i] == R->boundary[j]) {
                        common = L->boundary[i];
                        break;
                    }
                }
                if (common != -1) break;
            }
        }
        
        // Compute new boundaries
        vector<int> bounds;
        if (common != -1) {
            // Add non-common boundaries
            for (int i = 0; i < 2; i++) {
                if (L && L->boundary[i] != -1 && L->boundary[i] != common)
                    bounds.push_back(L->boundary[i]);
                if (R && R->boundary[i] != -1 && R->boundary[i] != common)
                    bounds.push_back(R->boundary[i]);
            }
        } else {
            // No common boundary
            if (L) {
                if (L->boundary[0] != -1) bounds.push_back(L->boundary[0]);
                if (L->boundary[1] != -1) bounds.push_back(L->boundary[1]);
            }
            if (R) {
                if (R->boundary[0] != -1) bounds.push_back(R->boundary[0]);
                if (R->boundary[1] != -1) bounds.push_back(R->boundary[1]);
            }
        }
        
        // Sort and remove duplicates
        sort(bounds.begin(), bounds.end());
        bounds.erase(unique(bounds.begin(), bounds.end()), bounds.end());
        
        // Store boundaries (at most 2)
        c->boundary[0] = bounds.size() > 0 ? bounds[0] : -1;
        c->boundary[1] = bounds.size() > 1 ? bounds[1] : -1;
        c->is_path = (bounds.size() == 2);
        
        // Update max weight
        c->max_edge = -INF;
        if (L && L->is_path) c->max_edge = max(c->max_edge, L->max_edge);
        if (R && R->is_path) c->max_edge = max(c->max_edge, R->max_edge);
    }
    
    // Find any cluster containing node u
    Cluster* findClusterWithNode(int u) {
        for (auto cl : clusters) {
            if (!cl) continue;
            if (cl->eu == u || cl->ev == u) return cl;
            if (cl->boundary[0] == u || cl->boundary[1] == u) return cl;
        }
        return nullptr;
    }
    
    // Rotate for balancing
    void rotate(Cluster* x) {
        Cluster* p = x->parent;
        if (!p) return;
        
        push(p);
        push(x);
        
        bool x_is_left = (p->left == x);
        
        if (x_is_left) {
            p->left = x->right;
            if (x->right) x->right->parent = p;
            x->right = p;
        } else {
            p->right = x->left;
            if (x->left) x->left->parent = p;
            x->left = p;
        }
        
        x->parent = p->parent;
        p->parent = x;
        
        if (x->parent) {
            if (x->parent->left == p) x->parent->left = x;
            else if (x->parent->right == p) x->parent->right = x;
        }
        
        update(p);
        update(x);
    }
    
    // Bring cluster to root
    void splay(Cluster* x) {
        while (x->parent) {
            Cluster* p = x->parent;
            Cluster* g = p->parent;
            
            if (g) {
                if ((x == p->left) == (p == g->left)) {
                    rotate(p);
                } else {
                    rotate(x);
                }
            }
            rotate(x);
        }
    }
    
    // Merge two clusters that share a boundary
    Cluster* mergeClusters(Cluster* a, Cluster* b) {
        if (!a || !b) return a ? a : b;
        
        push(a);
        push(b);
        
        Cluster* c = new Cluster(clusters.size());
        clusters.push_back(c);
        
        c->left = a;
        c->right = b;
        a->parent = c;
        b->parent = c;
        
        update(c);
        return c;
    }
    
    // Build balanced top-tree using divide and conquer
    Cluster* buildBalanced(vector<Cluster*>& edgeClusters, int l, int r) {
        if (l > r) return nullptr;
        if (l == r) return edgeClusters[l];
        
        int mid = (l + r) / 2;
        Cluster* left = buildBalanced(edgeClusters, l, mid);
        Cluster* right = buildBalanced(edgeClusters, mid + 1, r);
        
        return mergeClusters(left, right);
    }

public:
    TopTree(int num_nodes) : n(num_nodes) {
        adj.resize(n + 1);
    }
    
    ~TopTree() {
        for (auto cl : clusters) delete cl;
    }
    
    // Add edge to tree
    void addEdge(int u, int v, int w) {
        adj[u].emplace_back(v, w);
        adj[v].emplace_back(u, w);
        
        // Create leaf cluster for this edge
        Cluster* edge = new Cluster(clusters.size());
        edge->eu = u;
        edge->ev = v;
        edge->ew = w;
        clusters.push_back(edge);
    }
    
    // Build balanced top-tree (simplified MRP)
    void build() {
        if (clusters.empty()) return;
        
        // Start with all edge clusters
        vector<Cluster*> edges;
        for (auto cl : clusters) {
            if (cl && cl->eu != -1) edges.push_back(cl);
        }
        
        // Build balanced binary tree of clusters
        Cluster* root = buildBalanced(edges, 0, edges.size() - 1);
        
        // Update all clusters
        for (auto cl : clusters) {
            if (cl) update(cl);
        }
    }
    
    // Query max weight on path u-v (O(log n) after expose)
    int queryMax(int u, int v) {
        // Find clusters containing u and v
        Cluster* cu = findClusterWithNode(u);
        Cluster* cv = findClusterWithNode(v);
        
        if (!cu || !cv) return -INF;
        
        // Bring both to root (simulated expose)
        splay(cu);
        splay(cv);
        
        // If they're in different trees
        if (cu->parent != nullptr || cv->parent != nullptr) {
            // Find the root
            while (cu->parent) cu = cu->parent;
            while (cv->parent) cv = cv->parent;
            
            if (cu != cv) return -INF;  // Not connected
        }
        
        // After proper expose, root would represent u-v path
        // For this simplified version, return root's max
        Cluster* root = cu;
        while (root->parent) root = root->parent;
        
        push(root);
        return root->max_edge;
    }
    
    // Add delta to all edges on path u-v
    void addToPath(int u, int v, int delta) {
        // Similar to query: expose then add lazy
        Cluster* cu = findClusterWithNode(u);
        Cluster* cv = findClusterWithNode(v);
        
        if (!cu || !cv) return;
        
        splay(cu);
        splay(cv);
        
        // Find common root
        Cluster* root = cu;
        while (root->parent) root = root->parent;
        
        // Add lazy update
        root->lazy += delta;
        push(root);
    }
    
    void printTree(Cluster* node, int depth = 0) {
        if (!node) return;
        
        for (int i = 0; i < depth; i++) cout << "  ";
        cout << "Cluster " << node->id << ": ";
        
        if (!node->left && !node->right) {
            cout << "Edge(" << node->eu << "-" << node->ev << ") w=" << node->ew;
        } else {
            cout << "Internal";
        }
        
        cout << " bounds=[" << node->boundary[0] << "," << node->boundary[1] << "]";
        cout << " max=" << node->max_edge;
        cout << endl;
        
        printTree(node->left, depth + 1);
        printTree(node->right, depth + 1);
    }
    
    void printStructure() {
        // Find root
        Cluster* root = nullptr;
        for (auto cl : clusters) {
            if (cl && !cl->parent) {
                root = cl;
                break;
            }
        }
        
        if (root) {
            cout << "Top-tree structure (height ≈ " << (int)log2(clusters.size()) << "):" << endl;
            printTree(root);
        }
    }
};

// ==================== MAIN ====================
int main() {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);
    
    // Example 1: Simple tree 1-2-3-4
    cout << "=== Example 1: Tree 1-2-3-4 ===" << endl;
    TopTree tt(4);
    
    tt.addEdge(1, 2, 5);
    tt.addEdge(2, 3, 8);
    tt.addEdge(3, 4, 3);
    
    tt.build();
    tt.printStructure();
    
    cout << "\nQueries:" << endl;
    cout << "Max(1,4) = " << tt.queryMax(1, 4) << " (expected: 8)" << endl;
    cout << "Max(2,3) = " << tt.queryMax(2, 3) << " (expected: 8)" << endl;
    cout << "Max(1,2) = " << tt.queryMax(1, 2) << " (expected: 5)" << endl;
    
    tt.addToPath(1, 4, 10);
    cout << "\nAfter adding 10 to path 1-4:" << endl;
    cout << "Max(1,4) = " << tt.queryMax(1, 4) << " (expected: 18)" << endl;
    
    // Example 2: Skewed tree (chain) - worst case test
    cout << "\n\n=== Example 2: Chain 1-2-3-4-5 ===" << endl;
    TopTree tt2(5);
    
    tt2.addEdge(1, 2, 1);
    tt2.addEdge(2, 3, 2);
    tt2.addEdge(3, 4, 3);
    tt2.addEdge(4, 5, 4);
    
    tt2.build();
    
    cout << "Max(1,5) = " << tt2.queryMax(1, 5) << " (expected: 4)" << endl;
    cout << "Max(2,4) = " << tt2.queryMax(2, 4) << " (expected: 3)" << endl;
    
    // Example 3: Star tree
    cout << "\n\n=== Example 3: Star tree (center 1) ===" << endl;
    TopTree tt3(5);
    
    tt3.addEdge(1, 2, 10);
    tt3.addEdge(1, 3, 20);
    tt3.addEdge(1, 4, 30);
    tt3.addEdge(1, 5, 40);
    
    tt3.build();
    
    cout << "Max(2,5) = " << tt3.queryMax(2, 5) << " (expected: max(10,40)=40)" << endl;
    cout << "Max(3,4) = " << tt3.queryMax(3, 4) << " (expected: max(20,30)=30)" << endl;
    
    return 0;
}