"""PyTorch equivalents of the two FlashAttention calls used by ActLoc at batch size 1."""
import sys
from types import ModuleType

import torch
from torch import nn
from torch.nn.functional import scaled_dot_product_attention


def attend(q, k, v, scale=None):
    # FlashAttention uses [tokens, heads, width], SDPA uses [batch, heads, tokens, width].
    q, k, v = (t.transpose(0, 1).unsqueeze(0) for t in (q, k, v))
    out = scaled_dot_product_attention(q, k, v, dropout_p=0.0, scale=scale)
    return out.squeeze(0).transpose(0, 1).contiguous()


def check_sequence(tokens, offsets):
    if offsets.tolist() != [0, len(tokens)]:
        raise ValueError("CPU adapter expects one unpadded waypoint at a time")


class SelfAttention(nn.Module):
    def __init__(self, embed_dim, num_heads, cross_attn, dropout, use_flash_attn, causal,
                 return_residual, qkv_proj_bias, out_proj_bias, **factory):
        super().__init__()
        if cross_attn or causal or return_residual:
            raise ValueError("Unsupported attention configuration")
        self.heads = num_heads
        # Parameter names and packing must match the released state dict.
        self.Wqkv = nn.Linear(embed_dim, 3 * embed_dim, bias=qkv_proj_bias, **factory)
        self.out_proj = nn.Linear(embed_dim, embed_dim, bias=out_proj_bias, **factory)

    def forward(self, x, cu_seqlens, max_seqlen):
        check_sequence(x, cu_seqlens)
        qkv = self.Wqkv(x).reshape(len(x), 3, self.heads, -1)
        return self.out_proj(attend(*qkv.unbind(1)).reshape_as(x))


class CrossAttention(nn.Module):
    def __init__(self, softmax_scale, attention_dropout, causal):
        super().__init__()
        if causal:
            raise ValueError("ActLoc requires bidirectional attention")
        self.scale = softmax_scale

    def forward(self, q, kv, cu_seqlens, max_seqlen, cu_seqlens_k, max_seqlen_k):
        check_sequence(q, cu_seqlens)
        check_sequence(kv, cu_seqlens_k)
        return attend(q, *kv.unbind(1), scale=self.scale)


def import_cpu_model():
    """Bind the two imports in the original encoder modules without editing the checkout."""
    key = "flash_attn.modules.mha"
    if key in sys.modules or "models.model" in sys.modules:
        raise RuntimeError("Use a fresh process when switching attention backends")
    module = ModuleType(key)
    module.MHA = SelfAttention
    module.FlashCrossAttention = CrossAttention
    sys.modules[key] = module
    try:
        from actloc_core import torch_utils
        return torch_utils
    finally:
        del sys.modules[key]
